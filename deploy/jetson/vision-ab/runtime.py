"""Read-only image consumer. One process per active vessel task, nothing written to the boat API."""
import http.client,sys,json,threading,time,queue
from collections import deque
import cv2 as cv,numpy as np
from maths import root,ray,recover,refine,landmarks,follow
from probe import raw_box_outline,StereoProbe
from clocking import read_part,wall_stamp
cv.setNumThreads(1)
maps=cv.convertMaps(*StereoProbe(root/'stereo-usb-1280x720.npz').left_maps,cv.CV_32FC1)
def now():return time.time_ns()//1000000
def rawbox(m):
    if m.get('size')!=[640,360]:raise ValueError('unexpected 01 geometry')
    xs,ys=raw_box_outline(m['box'],maps).T
    return [round(float(v),1) for v in (1279-xs.max(),719-ys.max(),1279-xs.min(),719-ys.min())]
def process(k,m,pair):
    if pair is None or pair.shape!=(720,2560,3):raise ValueError('wrong stereo shape')
    box=rawbox(m) if k==0 else m['box']
    x,y,r,b=box
    if not (0<=x<r<=1280 and 0<=y<b<=720 and .6<=m['score']<=1):raise ValueError('invalid box')
    value=None
    if k==0:value=recover(pair,box,m['score'])
    elif not m.get('xy'):value=refine(k,pair,m) or refine(k,pair,m,True)
    return dict(box=box,value=value)
def gray(pair):return cv.flip(cv.cvtColor(pair[:,:1280],cv.COLOR_BGR2GRAY),-1)
class Chain:
    def __init__(self,k,ts,pair,box):
        self.k=k; self.ts=self.last=ts; self.box=box; self.steps=0
        self.old=gray(pair); self.pts=landmarks(self.old,box)
    def advance(self,ts,img):
        if not self.last<ts<=self.ts+390 or self.steps>=6:return
        frame=gray(img)
        f=follow(self.old,frame,self.pts,self.box)
        if not f:return
        self.pts,self.box,lines=f
        self.last=ts; self.steps+=1; self.old=frame
        x,y,r,b=self.box
        return dict(ts=ts,ray=ray(self.k,(x+r)/2,(y+b)/2),lines=lines)
lock=threading.Lock()
def emit(**packet):
    with lock:print(json.dumps(packet,allow_nan=False,separators=(',',':')),flush=True)
class Stream:
    def __init__(self,k,port):
        self.k=k; self.port=port; self.buffer=deque(maxlen=15)
        self.jobs=queue.Queue(1); self.wake=threading.Event()
        threading.Thread(target=self.read,daemon=True).start()
        threading.Thread(target=self.run,daemon=True).start()
    def read(self):
        while True:
            conn=http.client.HTTPConnection('127.0.0.1',self.port,timeout=1.25)
            try:
                conn.request('GET','/record.mjpg')
                resp=conn.getresponse()
                if resp.status!=200:raise OSError('no feed')
                while True:
                    msg=read_part(resp)
                    if not msg:break
                    stamp=wall_stamp(msg[0])
                    if not stamp:continue
                    ts=stamp//1000000
                    if self.buffer and ts<=self.buffer[-1][0]:continue
                    self.buffer.append((ts,msg[1]))
                    self.wake.set()
            except (OSError,ValueError,http.client.HTTPException):pass
            finally:
                conn.close()
                self.buffer.clear()
            time.sleep(.5)
    def submit(self,m):
        if self.jobs.full():
            try:self.jobs.get_nowait()
            except queue.Empty:pass
        self.jobs.put_nowait(m);self.wake.set()
    def loop(self):
        k=self.k; chains=[]
        while True:
            self.wake.wait(.06);self.wake.clear()
            pool=list(self.buffer)
            try:m=self.jobs.get_nowait()
            except queue.Empty:m=None
            if m:
                t=m['ts'];row=None
                # Millisecond rounding only. Do not substitute the nearest video frame.
                samples=[jpg for ts,jpg in pool if abs(ts-t)<=1]
                if len(samples)==1 and 0<=now()-t<=320:
                    pair=cv.imdecode(np.frombuffer(samples[0],np.uint8),cv.IMREAD_COLOR)
                    row=process(k,m,pair)
                output={'k':k,'ts':t,'kind':'depth','paired':bool(row)}
                if row:
                    output['box']=row['box']
                    if row['value']:
                        v=row['value']
                        output.update(xy=v['xy'],ray=v['ray'],matches=v['count'])
                emit(**output)
                if row and (row['value'] or m.get('xy')) and now()-t<400:
                    chains.append(Chain(k,t,pair,row['box']))
                    chains=chains[-3:]
            chains=[ch for ch in chains if 0<=now()-ch.ts<=400 and ch.steps<6]
            # Decode a given exposure once for overlapping anchors.
            for stamp,jpg in pool:
                active=[ch for ch in chains if ch.last+1<stamp<=ch.ts+390 and ch.steps<6 and now()-ch.ts<=400]
                if not active:continue
                img=cv.imdecode(np.frombuffer(jpg,np.uint8),cv.IMREAD_COLOR)
                if img is None or img.shape!=(720,2560,3):continue
                for ch in active:
                    v=ch.advance(stamp,img)
                    if not v:ch.steps=6;continue
                    emit(kind='flow',k=k,ts=ch.ts,frame=stamp,ray=v['ray'],count=len(v['lines']))
                if not self.jobs.empty():break
    def run(self):
        while True:
            try:self.loop()
            except Exception as e:
                emit(kind='error',k=self.k,reason=type(e).__name__)
                time.sleep(.1)
if __name__=='__main__':
    streams=[Stream(k,p) for k,p in enumerate([8098,18092,18093])]
    emit(kind='ready')
    for line in sys.stdin:
        item=json.loads(line)
        streams[item['k']].submit(item)
