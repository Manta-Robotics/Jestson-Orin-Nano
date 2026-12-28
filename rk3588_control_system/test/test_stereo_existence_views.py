"""Exercise the installed preview scheduler and JSONL writer without opening hardware."""
import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
sys.path.insert(0,str(ROOT/'models/installed/dual-zws20261214-174054/zws20261214-182346'))
import stereo_views as v
import fast_preview
import stereo_vessel_tracker
from manta_frame_log import FrameLog

class Detector:
    measure=fast_preview.PreviewDetector.measure
    def __init__(self,path):pass
    def validate(self):pass
    def close(self):pass
    def __call__(self,image):
        return [120,210,215,280,.78]

class Identity:
    track_id=8
    def reset(self):pass
    def update(self,rows,*args):return rows[0] if rows else None

def drive(mode,folder):
    task=(mode,('req',1),1)
    pair=np.zeros((720,2560,3),np.uint8)
    path=folder/'vessel.engine'
    path.write_bytes(b'synthetic')
    (folder/'engine_check.json').write_text(json.dumps({'engine_sha256':hashlib.sha256(path.read_bytes()).hexdigest()}))
    source=[None]*3
    results=[None]*3
    seen=[]
    submitted=[]
    feed=NS(closed=False,reset=lambda *_:None,submit=lambda *a:submitted.append((a[1],a[-1])))
    auto=NS(display=[None]*3,reset=lambda *_:None,take=lambda k,_:source[k])
    def frame(n):
        stamp=time.time_ns()
        source[:]=[(stamp,pair,n)]*3
    def advance(_):
        seen.append(results.copy())
        if len(seen)==2:feed.closed=True
        else:frame(2)
    frame(1)
    log=FrameLog('views',folder)
    try:
        with patch.multiple(v,frame_log=log,current_task=task,MODEL=folder,results=results,
                            time=NS(time_ns=time.time_ns,monotonic_ns=time.monotonic_ns,sleep=advance),
                            queue=source,create=True), \
             patch.object(fast_preview,'PreviewDetector',Detector), \
             patch.object(stereo_vessel_tracker,'VesselTracker',Identity), \
             patch.dict(os.environ,{'MANTA_VESSEL_GPU_STREAMS':'1'}):
            v.detect(auto,feed)
    finally:
        log.close()
    return seen,submitted,[r for p in folder.glob('views-*.jsonl')
                           for r in map(json.loads,p.read_bytes().splitlines()) if r['kind']=='inference']

class TestViewFilter(unittest.TestCase):
    def test_manual_first_hit_never_reaches_depth_second_hit_preserves_raw_score(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
            seen,_,rows=drive('manual',Path(tmp))
        self.assertEqual(len(rows),6)
        for k in range(3):
            self.assertNotIn('measured_box',seen[0][k][2])
            self.assertEqual(seen[0][k][1],'candidate')
            self.assertEqual(seen[1][k][2]['instant_score'],.78)
            self.assertEqual(seen[1][k][1],'detected')
            self.assertEqual([r['bayes']['accepted'] for r in rows if r['camera']==k+1],[False,True])

    def test_auto_only_passes_confirmed_measurements_to_feed(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
            _,submitted,rows=drive('vessel',Path(tmp))
        self.assertEqual(len(rows),4)
        self.assertEqual([(k,box is not None) for k,box in submitted],[(1,False),(2,False),(1,True),(2,True)])
        self.assertTrue(all(r['score']==.78 for r in rows))

if __name__=='__main__':
    unittest.main()
