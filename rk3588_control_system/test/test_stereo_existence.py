"""Synthetic detections only. No live inference, camera, server or control access."""
import json
import math
from pathlib import Path
from queue import SimpleQueue
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
import manta_frame_log
import manta_cuda
import stereo_vessel_worker as worker

class TestExistence(unittest.TestCase):
    def new(self):
        from stereo_existence import ExistenceFilter
        return ExistenceFilter()

    def test_posterior_odds_and_hysteresis(self):
        f = self.new()
        # Prior odds 1/4, LR+ = 8, LR- = 2/9. Two hits then three misses.
        for i,(p,confirmed,accepted) in enumerate([
            (2/3,False,False), (16/17,True,True), (32/41,True,False),
            (64/145,True,False), (128/857,False,False)]):
            row = f.update(100*i+1,7,i<2)
            self.assertAlmostEqual(row['p_exist'],p,places=5)
            self.assertAlmostEqual(row['log_odds'],math.log(p/(1-p)),places=5)
            self.assertIs(row['confirmed'],confirmed)
            self.assertIs(row['accepted'],accepted)

    def test_cross_camera_track_loss_gap_and_task_reset(self):
        f,g = self.new(),self.new()
        f.update(100,5,True)
        self.assertFalse(g.update(200,5,True)['accepted'])
        self.assertTrue(f.update(200,5,True)['accepted'])
        self.assertFalse(f.update(300,6,True)['accepted'])
        self.assertTrue(f.update(400,6,True)['accepted'])
        self.assertFalse(f.update(900,6,True)['accepted'])
        self.assertTrue(f.update(1000,6,True)['accepted'])
        self.assertFalse(f.update(1100,None,False)['confirmed'])
        self.assertFalse(f.update(1200,6,True)['accepted'])
        f.reset()
        self.assertFalse(f.update(1250,6,True)['accepted'])

    def test_duplicate_stale_and_missing_ids_never_confirm(self):
        f = self.new()
        a = f.update(100,5,True)
        for t in (100,95,float('nan')):
            b = f.update(t,5,True)
            self.assertEqual(b['log_odds'],a['log_odds'])
            self.assertFalse(b['accepted'])
        self.assertFalse(f.skip('expired')['accepted'])
        self.assertEqual(f.skip('expired')['log_odds'],a['log_odds'])
        self.assertTrue(f.update(200,5,True)['accepted'])
        self.assertFalse(f.update(250,None,True)['accepted'])

    def test_saturation_and_recovery(self):
        f = self.new()
        for i in range(100):
            a=f.update(i+1,2,True)
        self.assertAlmostEqual(a['p_exist'],.99)
        for i in range(4):
            self.assertFalse(f.update(110+i,2,False)['accepted'])
        self.assertFalse(f.skip('duplicate')['confirmed'])
        for i in range(200):
            a=f.update(120+i,None,False)
        self.assertAlmostEqual(a['p_exist'],.01)
        self.assertFalse(f.update(350,3,True)['accepted'])
        self.assertTrue(f.update(390,3,True)['accepted'])

    def test_worker_filters_output_and_preserves_raw_evidence_in_jsonl(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
            messages,rows=drive_worker(Path(tmp))
        self.assertEqual([m['status'] for m in messages],['no_target','detected','no_target','detected'])
        self.assertEqual(messages[1]['model_confidence'],.81)
        self.assertTrue(messages[1]['depth_valid'])
        for m in messages[::2]:
            self.assertIsNone(m['image']['bbox_xyxy_px'])
            self.assertIsNone(m['xyz_camera_m'])
            self.assertIsNone(m['model_confidence'])
            self.assertNotIn('track_id',m)
        self.assertEqual(rows[0]['candidate_score'],.81)
        self.assertEqual([r['bayes']['event'] for r in rows],['hit','hit','miss','hit'])
        self.assertEqual([r['bayes']['accepted'] for r in rows],[False,True,False,True])
        self.assertAlmostEqual(rows[0]['bayes']['p_exist'],2/3,places=5)

    def test_both_log_paths_write_json_on_disk(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
            log=manta_frame_log.FrameLog('views',Path(tmp))
            epoch=('manual',('req',2),1)
            try:
                for k in range(3):
                    b=self.new().update(20,4,True)
                    log.infer(epoch,k,20000000,1,'candidate','detected',dict(confidence=.8),None,4,None,epoch,b)
            finally:
                log.close()
            rows=read_jsonl(Path(tmp))
            self.assertEqual([r['camera'] for r in rows],[1,2,3])
            self.assertTrue(all(not r['bayes']['accepted'] and r['score']==.8 for r in rows))

def read_jsonl(folder):
    return [r for path in folder.glob('*.jsonl') for r in map(json.loads,path.read_bytes().splitlines())
            if r['kind']=='inference']

def drive_worker(folder):
    q=SimpleQueue()
    q.put(dict(request_id='t',generation=1,target_type='vessel',model_id='vessel',requested_at_ms=1,model={}))
    eye=np.zeros((360,640,3),np.uint8)
    maps=np.meshgrid(np.arange(640,dtype=np.float32),np.arange(360,dtype=np.float32))
    probe=NS(left_maps=tuple(maps),work_size=(640,360),focal=700.,baseline=.2,
             measure_disparities=lambda *a:[.1,.2,1.])
    pipeline=NS(start=lambda *a:(eye,NS(result=lambda:(None,None))),close=lambda:None)
    clock=Mock()
    stamps=iter([1000,1150,1300,1450])
    def read():
        t=next(stamps)
        clock.monotonic.return_value=t/1000
        clock.monotonic_ns.return_value=t*1000000
        if t==1450:q.put(None)
        return eye,t,t
    camera=NS(read=read,close=lambda:None,thread=NS(is_alive=lambda:False))
    hit=([60,60,160,125],.81)
    m=(hit,hit,False,False)
    detections=iter([m,m,(None,None,False,False),m])
    args=NS(preview=False,calibration=None,device=None,record_experiment=False)
    log=manta_frame_log.FrameLog('worker',folder)
    msgs=[]
    with patch.object(manta_frame_log,'FrameLog',lambda *a:log), \
         patch.object(manta_cuda,'StereoPipeline',lambda *a:pipeline), \
         patch.multiple(worker,time=clock,Thread=Mock(),SimpleQueue=lambda:q,
                        StereoProbe=lambda *a,**kw:probe,LatestStereoFrame=lambda *a:camera,
                        load_target=lambda task:(object(),NS(track_id=9)),emit=msgs.append,
                        detect_target=lambda *a:next(detections)):
        worker.run(args)
    return [m for m in msgs if m['type']=='observation'],read_jsonl(folder)

if __name__=='__main__':
    unittest.main()
