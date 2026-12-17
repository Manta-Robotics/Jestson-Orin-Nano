"""Isolated Jetson frame scheduler. One engine, per-camera bounded jobs, immutable frame IDs."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import time, threading
class FrameBank:
    def __init__(self):
        self.buffers=[deque(maxlen=5) for _ in range(3)]
        self.lock=threading.Lock()
        self.used=[-1]*3
    def offer(self,k,s):
        with self.lock:
            q=self.buffers[k]
            if q and s[0]<=q[-1][0]:return False
            q.append(s)
            return True
    def take(self,now):
        with self.lock:
            rows=[[s for s in q if s[0]>self.used[k] and 0<=now-s[0]<=135_000_000] for k,q in enumerate(self.buffers)]
            if not any(rows):return [None]*3
            pivot=min(q[-1][0] for q in rows if q)
            result=[]
            for k,q in enumerate(rows):
                if not q:result.append(None);continue
                best=min(q,key=lambda s:abs(s[0]-pivot))
                # Prefer simultaneity only when inexpensive. Never delay fresh streams for a stalled one.
                if q[-1][0]-best[0]>50_000_000:best=q[-1]
                self.used[k]=best[0];result.append(best)
            return result

class EngineResults(list):
    def __init__(self,signal):
        super().__init__([None,None,None])
        self.signal=signal
    def __setitem__(self,k,v):
        super().__setitem__(k,v)
        self.signal.set()

class LivePreview:
    """Use an isolated stereo_views.detect worker. No publication to vessel controls."""
    def __init__(self,module,matchers,locate,clock,emit):
        self.module=module;self.matchers=matchers;self.locate=locate
        self.clock=clock;self.emit=emit
        self.event=threading.Event()
        self.bank=FrameBank();self.pool=ThreadPoolExecutor(3,thread_name_prefix='xy')
        self.busy=[None]*3;self.pending=deque();self.seq=[0]*3
        self.module.results=EngineResults(self.event)
        self.age=.320
    def try_finish(self,force=False):
        now=self.clock()
        while self.pending:
            group=self.pending[0];futures=group['futures']
            if not force and now-group['t']<.235 and not all(f is None or f.done() for f in futures):return
            self.pending.popleft()
            for k,f in enumerate(group.pop('futures')):
                row=group['v'][k]
                if row is None:continue
                if f is not None:
                    if f.done():
                        try:row['xy']=f.result()
                        except Exception as e:
                            row['skip']='error_depth'
                            print('depth task failed',type(e).__name__,flush=True)
                    else:row['skip']='late_depth'
                if now-row['due']>self.age:
                    row['xy']=None;row['skip']='stale'
            group['end']=round(now,5)
            self.emit(group)
    def tick(self):
        self.try_finish()
        begin=self.clock()
        snap=self.bank.take(time.time_ns())
        if not any(snap):return False
        v=self.module
        task=v.current_task
        wait=set()
        info=[None]*3;work=[None]*3
        for k,item in enumerate(snap):
            if item is None:continue
            self.seq[k]+=1
            v.queue[k]=(item[0],item[1],self.seq[k]);wait.add(k)
        deadline=begin+.215
        while wait:
            self.event.clear()
            for k in tuple(wait):
                stamp,pair,n,i,pts,due=snap[k]
                hit=v.results[k]
                if not hit or hit[0]!=stamp or hit[3]!=task:continue
                wait.remove(k)
                meta=v.view_meta(k,self.seq[k],stamp,task,b'',hit)
                state=meta.get('state')
                raw=(hit[2] or {}).get('measured_box')
                box=list(map(float,raw)) if raw is not None else None
                valid=state not in ('pending','loading','ready','expired','error','paused',None)
                row=info[k]=dict(n=n,i=i,pts=pts,due=round(due,5),new=True,ready=valid,state=state,
                    tracking=meta.get('tracking_state'),box=box,score=meta.get('score'),ts=stamp//1000000,meta=meta,xy=None,det_s=round(self.clock(),5))
                if box and state=='detected' and row['tracking']=='observed' and 'display_eye' not in meta:
                    if self.busy[k] is not None and not self.busy[k].done():
                        row['skip']='busy_depth'
                    elif self.clock()-due<.25:
                        work[k]=self.busy[k]=self.pool.submit(self.locate,k,pair,dict(xyxy=box,confidence=meta.get('score') or 0.),self.matchers[k],stamp)
                    else:row['skip']='expired'
            self.try_finish()
            if not wait or self.clock()>=deadline:break
            self.event.wait(.003)
        for k in wait:
            _,_,n,i,pts,due=snap[k]
            info[k]=dict(n=n,i=i,pts=pts,due=round(due,5),new=True,ready=False,state='timeout',xy=None,box=None)
        if task==v.current_task:
            self.pending.append(dict(event='tick',t=round(begin,5),out=round(self.clock(),5),futures=work,v=info))
        return True
    def close(self):
        self.pool.shutdown(wait=True)
        self.try_finish(True)
