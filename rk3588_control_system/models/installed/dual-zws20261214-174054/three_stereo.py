"""三套并排双目相机共用一个模型。仅提供检测结果，不发控制或测距指令。"""
import argparse, json, threading, time, sys
from pathlib import Path
import numpy as np
import cv2

HERE=Path(__file__).resolve().parent

def split_pair(frame, rotate):
    if frame is None or frame.shape[:2]!=(720,2560):
        raise ValueError("需要一帧 2560x720 的同步左右眼图像")
    eyes=np.hsplit(frame,2)
    # 录像两半分别倒置，不能旋转整张图后误换左右眼。
    return [cv2.rotate(im,cv2.ROTATE_180) if rotate else np.ascontiguousarray(im) for im in eyes]

from small_detector import detect_one,refine,Ort

class Detector:
    """整图强检出只推理一次。弱信号只用来选区，输出仍要求本帧检测达到 0.60。"""
    def __init__(self, path):
        if path.suffix=='.onnx':
            self.predict=Ort(path)
        else:
            from ultralytics import YOLO
            self.model=YOLO(str(path),task='detect')
            self.predict=self.predict_yolo
    def predict_yolo(self,rgb):
        bgr=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
        result=self.model.predict(bgr,imgsz=640,rect=False,conf=.001,iou=.55,max_det=1,
                                  device="0",verbose=False)[0]
        if self.model.names!={0:"vessel"}:raise ValueError(self.model.names)
        boxes=result.boxes.data.cpu().tolist()
        return boxes[0][:5] if boxes and boxes[0][5]==0 else None
    def __call__(self,im):
        full=detect_one(self.predict,im)
        return refine(self.predict,im,full)[0]
    def measure(self,im,previous,deadline):
        full=detect_one(self.predict,im)
        if deadline is not None and time.monotonic_ns()>=deadline:return None,False
        return refine(self.predict,im,full,previous)

class ThreeStereo:
    """单消费者。以完整双目帧为单位更新，每路独立去重，绝不跨帧沿用检测框。"""
    def __init__(self,detect,eye='L'):
        if eye not in ('L','R','both'):raise ValueError('无效检测眼')
        self.eye=eye
        self.detect=detect
        self.last=[-1]*3
        self.history={}

    def process(self,channel,seq,eyes,captured_ns=None,deadline_ms=400,video_s=None):
        if channel not in (0,1,2) or seq<=self.last[channel]:raise ValueError("通道或帧号无效")
        if len(eyes)!=2 or any(im.shape!=(720,1280,3) for im in eyes):raise ValueError("单眼图像尺寸错误")
        self.last[channel]=seq
        result=dict(camera=channel,frame=seq,read_ns=captured_ns,L=None,R=None,detector_eye=self.eye,rechecks=0)
        measurement_s=captured_ns/1e9 if captured_ns is not None else video_s
        deadline=captured_ns+int(deadline_ms*1e6) if captured_ns is not None else None
        for key,im in zip(("L","R"),eyes):
            if self.eye!='both' and key!=self.eye:continue
            if captured_ns is not None and time.monotonic_ns()-captured_ns > deadline_ms*1e6:break
            prev=self.history.pop((channel,key),None)
            hint=None
            if prev and measurement_s is not None and seq==prev[0]+1 and 0<measurement_s-prev[1]<=.20:
                hint=prev[2]
            if hasattr(self.detect,'measure'):
                result[key],retried=self.detect.measure(im,hint,deadline)
                result['rechecks']+=int(retried)
            else:
                result[key]=self.detect(im)
        if captured_ns is not None:
            result["age_ms"]=round((time.monotonic_ns()-captured_ns)/1e6,2)
            if time.monotonic_ns()>=deadline:
                for k in "LR":self.history.pop((channel,k),None)
                result.update(L=None,R=None,status="expired")
                return result
        if measurement_s is not None:
            for key in "LR":
                if result[key] is not None:self.history[channel,key]=(seq,measurement_s,result[key])
        n=sum(result[k] is not None for k in ("L","R"))
        result["status"]=("no_target","one_eye","both_boxes")[n]
        if self.eye!='both' and n:
            result["status"]="detected"
        return result

class Latest(threading.Thread):
    """独立取流，只保留各自最新的一对。某相机掉线时其他通道仍能刷新。"""
    def __init__(self,path):
        super().__init__(daemon=True)
        self.path=path
        self.value=None
        self.error=None
        self.stop=threading.Event()

    def run(self):
        cap=cv2.VideoCapture(self.path,cv2.CAP_V4L2)
        try:
            if not cap.isOpened():raise RuntimeError(self.path)
            cap.set(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH,2560)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT,720)
            cap.set(cv2.CAP_PROP_FPS,30)
            cap.set(cv2.CAP_PROP_BUFFERSIZE,1)
            seq=0
            while not self.stop.is_set():
                ok,im=cap.read()
                if not ok or im.shape[:2]!=(720,2560):raise RuntimeError("采集异常 "+self.path)
                self.value=(seq,time.monotonic_ns(),im)
                seq+=1
        except Exception as e:
            self.error=str(e)
        finally:
            cap.release()

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--model",type=Path,default=HERE/"vessel.engine")
    ap.add_argument("--cycles",type=int,default=30)
    ap.add_argument("--rotate",type=int,nargs=3,choices=(0,180),default=[180]*3)
    ap.add_argument("--eye",choices=["L","R","both"],default="L",help="选择运行模型的单眼，both 表示分别推理")
    group=ap.add_mutually_exclusive_group()
    group.add_argument("--devices",nargs="+")
    group.add_argument("--replay",type=str,help="同一水面录像取三个时段回放")
    args=ap.parse_args()
    if args.cycles<1:ap.error("cycles 必须大于零")
    cv2.setNumThreads(1)
    det=Detector(args.model)
    samples=[[cv2.imread(str(HERE/"sample"/f"{i}_{eye}.jpg")) for eye in "LR"] for i in range(3)]
    det(samples[0][int(args.eye=="R")])
    mux=ThreeStereo(det,args.eye)
    cameras=[];videos=[];offsets=[1787,1910,2040]
    n=len(args.devices) if args.devices else 3
    count=[0]*n;expired=[0]*n; ages=[[] for _ in count]
    if args.devices:
        if not 1<=n<=3 or len({Path(p).resolve() for p in args.devices})!=n:ap.error("需要 1 至 3 个不同的双目视频设备")
        cameras=[Latest(p) for p in args.devices]
        for c in cameras:c.start()
    elif args.replay:
        for start in offsets:
            cap=cv2.VideoCapture(args.replay)
            if not cap.isOpened() or not cap.set(cv2.CAP_PROP_POS_FRAMES,start):raise ValueError(args.replay)
            videos.append(cap)
    start=time.monotonic()
    try:
        while min(count)<args.cycles:
            if cameras and time.monotonic()-start>max(15,args.cycles*1.5):
                raise TimeoutError("相机取流超时 "+str([(c.path,c.error) for c in cameras]))
            for i in range(n):
                if count[i]>=args.cycles:continue
                stamp=None;video_s=None
                if cameras:
                    pair=cameras[i].value
                    if pair is None or pair[0]<=mux.last[i]:continue
                    seq,stamp,im=pair
                    eyes=split_pair(im,args.rotate[i])
                elif videos:
                    ok,im=videos[i].read()
                    if not ok:raise EOFError("录像结束")
                    seq=offsets[i]+count[i]
                    video_s=videos[i].get(cv2.CAP_PROP_POS_MSEC)/1000.
                    eyes=split_pair(im,args.rotate[i])
                else:
                    seq=count[i]
                    eyes=samples[(i+seq)%3]
                result=mux.process(i,seq,eyes,stamp,video_s=video_s)
                print(json.dumps(result),flush=True)
                if stamp is not None:ages[i].append(result["age_ms"])
                if result["status"]=="expired":expired[i]+=1
                count[i]+=1
            if cameras:time.sleep(.001)
    finally:
        for c in cameras:c.stop.set()
        for c in cameras:c.join(2)
        for v in videos:v.release()
    elapsed=time.monotonic()-start
    print(json.dumps(dict(mode="live" if cameras else "replay" if videos else "sample",pairs=count,
        expired=expired,wall_s=round(elapsed,2),per_camera_hz=[round(v/elapsed,2) for v in count],
        p95_read_to_result_ms=[round(float(np.percentile(a,95)),2) if a else None for a in ages])),file=sys.stderr)

if __name__=="__main__":main()

