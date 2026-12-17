"""轻量体检。用合成左右眼测试隔离、超时及清除逻辑，无需启动相机。"""
import time
import unittest
import numpy as np
from three_stereo import split_pair, ThreeStereo

class Check(unittest.TestCase):
    def setUp(self):
        l=np.zeros((720,1280,3),np.uint8)
        l[0,0]=31
        r=l.copy()
        r[0,0]=60
        self.frame=np.hstack([l,r])
        self.det=lambda img:int(img[-1,-1,0]) or None
        self.mux=ThreeStereo(self.det,'both')
    def test_order_channels(self):
        for c in (2,0,1):
            r=self.mux.process(c,3,split_pair(self.frame,True))
            self.assertEqual((r["camera"],r["L"],r["R"]),(c,31,60))
        with self.assertRaises(ValueError):
            self.mux.process(2,3,split_pair(self.frame,True))
        with self.assertRaises(ValueError):
            self.mux.process(0,2,split_pair(self.frame,True))
    def test_no_stale_box(self):
        eyes=split_pair(self.frame,True)
        self.assertEqual(self.mux.process(1,0,eyes)["status"],"both_boxes")
        self.assertEqual(self.mux.process(1,1,eyes,time.monotonic_ns()-10**9)["status"],"expired")
        result=self.mux.process(1,2,[np.zeros_like(eyes[0]),eyes[1]])
        self.assertEqual(result["status"],"one_eye")
        self.assertIsNone(result["L"])
        r=self.mux.process(1,3,split_pair(self.frame,False))
        self.assertEqual((r["L"],r["R"],r["status"]),(None,None,"no_target"))
    def test_slow(self):
        def slow(im):
            time.sleep(.01)
            return 1
        m=ThreeStereo(slow)
        eyes=split_pair(self.frame,True)
        r=m.process(0,1,eyes,time.monotonic_ns(),5)
        self.assertEqual((r["L"],r["R"],r["status"]),(None,None,"expired"))
    def test_one_inference_per_pair(self):
        inputs=[]
        def det(im):
            x=self.det(im)
            inputs.append(x)
            return x
        for key,unused,want in [('L','R',31),('R','L',60)]:
            m=ThreeStereo(det,key)
            for channel in (0,1,2):
                r=m.process(channel,1,split_pair(self.frame,True))
                self.assertEqual((r[key],r[unused],r['status']),(want,None,'detected'))
                r=m.process(channel,2,split_pair(self.frame,False))
                self.assertEqual((r[key],r[unused],r['status']),(None,None,'no_target'))
        self.assertEqual(inputs,[31,None]*3+[60,None]*3)
    def test_retry_uses_current_pixels_only(self):
        from small_detector import refine
        img=split_pair(self.frame,True)[0]
        old=dict(xyxy=[610,340,670,380],confidence=.9)
        self.assertEqual(refine(lambda _:None,img,None,old),(None,True))
        fresh,called=refine(lambda _:[295,300,355,340,.76],img,None,old)
        self.assertTrue(called)
        self.assertEqual(fresh['source'],'crop')
        self.assertNotEqual(old['xyxy'],fresh['xyxy'])
        self.assertEqual(refine(lambda _:[5,7,40,70,.8],img,None,old),(None,True))
        self.assertEqual(refine(lambda _:[295,300,355,340,.52],img,None,old),(None,True))
        self.assertEqual(refine(lambda _:None,img,None,None),(None,False))
    def test_hints_are_single_use_and_isolated(self):
        seen=[]
        class Mock:
            def measure(self,im,hint,deadline):
                seen.append(hint is not None)
                return (dict(xyxy=[1,2,3,4],confidence=.9) if len(seen) in [1,2,3,5,6] else None),False
        m=ThreeStereo(Mock(),'L')
        eyes=split_pair(self.frame,True)
        for ch,i,t in ((0,1,1.),(1,1,1.),(0,2,1.1),(0,3,1.18),(0,4,1.24),(1,2,1.35),(1,4,1.4)):
            m.process(ch,i,eyes,video_s=t)
        self.assertEqual(seen,[False,False,True,True,False,False,False])
    def test_dimensions(self):
        with self.assertRaises(ValueError):split_pair(self.frame[:100],True)

if __name__=="__main__":unittest.main()

