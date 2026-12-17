"""只处理预览框，复用 Manta-Robotics/Jestson-Orin-Nano 的 AdaptiveTargetFilter。

输入为像素 xyxy，计算时转成中心、宽高。传入的时间为采集时刻（秒）。
每个相机、每种目标各用一个独立实例。不修改检测原值，不发布预测目标。
"""
from dataclasses import dataclass
import math
import numpy as np
from face_track import AdaptiveTargetFilter

def iou(a, b):
    w=max(0.,min(a[2],b[2])-max(a[0],b[0]))
    h=max(0.,min(a[3],b[3])-max(a[1],b[1]))
    return w*h/max(1e-8,(a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-w*h)

def center(box):
    a,b,x,y=box
    return np.array([(a+x)*.5,(b+y)*.5,x-a,y-b],dtype=np.float32)

def corners(v,w,h):
    x,y,b,d=map(float,v)
    return [max(0.,x-b*.5),max(0.,y-d*.5),min(w,x+b*.5),min(h,y+d*.5)]

@dataclass
class Track:
    raw: list
    filt: AdaptiveTargetFilter

class PreviewFilter:
    """按相邻帧空间重叠进行一对一关联，不保存人脸特征或图像。"""
    def __init__(self, width=1280, height=720, gap=.35):
        self.w,self.h=width,height
        self.gap=gap
        self.reset()

    def reset(self):
        self.stamp=None
        self.tracks=[]

    def _filter(self):
        # 与 GitHub 配置的 0.82、3300、6、55、0.07 对应，按单眼宽度换算像素尺度。
        scale=self.w/1280.
        return AdaptiveTargetFilter(.82,3300*scale,6*scale,55*scale,.07)

    def update(self, boxes, stamp):
        if not math.isfinite(stamp) or (self.stamp is not None and stamp<=self.stamp):
            return []
        if self.stamp is None or stamp-self.stamp>self.gap:
            self.reset()
        self.stamp=stamp
        current=[]
        for hit in boxes:
            raw=list(map(float,hit['xyxy']))
            if len(raw)!=4 or not all(map(math.isfinite,raw)) or not math.isfinite(float(hit['confidence'])):continue
            if not (0<=raw[0]<raw[2]<=self.w and 0<=raw[1]<raw[3]<=self.h):continue
            current.append((hit,raw))
        # 交叉或遮挡出现歧义时重新初始化，避免把另一个目标的位置带进来。
        pairs=[]
        for i,(_,raw) in enumerate(current):
            for j,track in enumerate(self.tracks):
                score=iou(raw,track.raw)
                if score>=.18:pairs.append((score,i,j))
        links={}
        used=set()
        for score,i,j in sorted(pairs,reverse=True):
            if i in links or j in used:continue
            if any((u==i or v==j) and (u,v)!=(i,j) and s>=score-.08 for s,u,v in pairs):continue
            links[i]=j
            used.add(j)
        new=[];output=[]
        for i,(hit,raw) in enumerate(current):
            filt=self.tracks[links[i]].filt if i in links else self._filter()
            measurement=center(raw)
            result=corners(filt.apply(measurement,stamp),self.w,self.h)
            # 快速变向或明显尺度跳变时，不让平滑框离开当前实测目标。
            if iou(result,raw)<.62:
                filt.reset()
                filt.apply(measurement,stamp)
                result=raw
            elif i in links:
                # 双目预览的帧率低于云台。运动明显且预测与当前框偏差过大时，
                # 软限制偏移量，静止目标保留 GitHub 滤波器的抑抖能力。
                pixel=self.w/1280.
                tolerance=np.maximum(2*pixel,.03*measurement[2:])
                scale=np.r_[tolerance,2*tolerance]
                diff=center(result)-measurement
                residual=float(np.max(np.abs(diff)/scale))
                moving=min(1.,float(np.linalg.norm(filt.velocity))/(5*pixel))
                mix=1./(1.+(moving*residual)**2)
                result=[a+(b-a)*mix for a,b in zip(raw,result)]
            new.append(Track(raw,filt))
            output.append({**hit,'xyxy':result})
        self.tracks=new
        return output

    def one(self,hit,stamp):
        values=self.update([hit] if hit is not None else [],stamp)
        return values[0] if values else None

