"""Manual viewer only. Do not start cameras, create control requests or write worker observations."""
import sys,time,threading,json,math
from pathlib import Path
from preview_rescue import PreviewRescue
from manta_preview_pipeline import LivePreview,FrameBank,XY_MAX_NS
from manta_preview_xy import locate_frame
class MainPreview(LivePreview):
    """Poll 01 and 02 independently of the remaining 03 range job."""
    def try_finish(self,force=False):
        super().try_finish(force)
        if not force:
            self.poll_main()


class ManualPreview:
    def __init__(self,module):
        self.v=module
        self.active=None
        self.last_status=self.last_out=0
        self.enabled=True
        self.ins=[0]*3;self.done=[0]*3;self.located=[0]*3
        self.rate_start=time.monotonic();self.stats={}
        self.guard=threading.Lock()
        matchers=[PreviewRescue(module.HERE/'main-optics.json',module.SCRIPTS.parent/'data/calibration/stereo-usb-1280x720.npz') for _ in range(3)]
        if not all(m.matcher is not None for m in matchers):raise RuntimeError('preview calibration unavailable')
        self.live=MainPreview(module,matchers,locate_frame,time.monotonic,self.emit)
        self.live.poll_main=self.poll_main
        threading.Thread(target=self.sample,daemon=True,name='manual-input').start()
        print('MANTA preview ready: Dynamic01 + DynamicLab 02, stereo range 03',flush=True)
    def reset(self,task):
        with self.guard:
            self.active=None
            self.latest_rows=[None]*3
            self.main_seen=[0,0]
            self.live.pending.clear()
            self.live.bank=FrameBank()
            self.live.seq=[0]*3
            self.ins=[0]*3;self.done=[0]*3;self.located=[0]*3
            self.rate_start=time.monotonic();self.stats={}
            self.last_status=self.last_out=0
            if task[0]=='manual':self.active=task
    def sample(self):
        v=self.v
        while True:
            t=self.active
            if t is None or t!=v.current_task:
                time.sleep(.025);continue
            first=v.full_front.get() if v.full_front is not None else None
            data=[first[:2] if first else None,v.latest,v.third_latest]
            now=time.time_ns()
            with self.guard:
                if self.active!=t or v.current_task!=t:continue
                for k,s in enumerate(data):
                    if not s or s[0]<t[2] or not 0<=now-s[0]<135000000:continue
                    if k in (0,1):
                        # Lab computes its own depth, so it needs only the freshest complete pair.
                        prev=v.queue[k]
                        if prev is None or s[0]>prev[0]:
                            self.ins[k]+=1
                            self.live.seq[k]+=1
                            v.queue[k]=(s[0],s[1],self.live.seq[k])
                        continue
                    due=time.monotonic()-(time.time_ns()-s[0])/1e9
                    if self.live.bank.offer(k,(s[0],s[1],s[0],0,0,due)):self.ins[k]+=1
            time.sleep(.006)
    def poll_main(self):
        v=self.v
        epoch=self.active
        if not epoch or v.current_task!=epoch:return
        rows=[None]*3
        for k in (0,1):
            hit=v.results[k]
            if not hit or hit[3]!=epoch:continue
            stamp,state,box,_=hit
            if stamp<=self.main_seen[k] or stamp<epoch[2]:continue
            self.main_seen[k]=stamp
            meta=v.view_meta(k,self.live.seq[k],stamp,epoch,b'',hit)
            data=box or {}
            measured=data.get('measured_box')
            observed=state=='detected' and measured and meta.get('tracking_state')=='observed'
            rows[k]=dict(n=stamp,ts=stamp//1000000,state=state,ready=state not in ('error','expired'),
                     meta=meta,tracking=meta.get('tracking_state'),score=meta.get('score'),box=measured,
                     xy=data.get('lab_xy') if observed else None,
                     skip=None if observed else data.get('lab_reason',state))
        if any(rows) and epoch==v.current_task:self.emit(dict(v=rows))

    def emit(self,g):
        v=self.v
        if self.active is None or v.current_task!=self.active:return
        now_ns=time.time_ns()
        now=now_ns//1000000
        points=[None]*3;info=[None]*3;stamps=[]
        # Preserve each contributor's capture stamp. Only count or log new frames.
        for k,update in enumerate(g['v']):
            if update is not None:self.latest_rows[k]=update
            r=self.latest_rows[k]
            if not r or not r.get('ts') or not 0<=now_ns-r['n']<=XY_MAX_NS:continue
            if update and r['ready']:self.done[k]+=1
            meta=dict(r.get('meta') or {})
            meta.update(task_generation=self.active[1][1] if self.active[1] else None,range_test='waiting',reference_only=True,capture_age_ms=now-r['ts'])
            if r.get('skip'):meta['range_test']=r['skip']
            if k in (0,2):
                meta['range_profile'] = ('marked_%02d' % (k+1)
                    if meta.get('lab_method')=='side_paired_marks' else 'shared_side')
            q=r.get('xy')
            if k==0 and q:
                meta.update(range_profile='dynamic_01',estimated=bool(q.get('estimated')),
                            local_range_m=q.get('local_range_m'))
            if (r['ready'] and q and r['box'] and r['tracking']=='observed' and r['state']=='detected' and
                all(math.isfinite(q[a]) for a in ('x','y','m','deg')) and .20<q['m']<6.8):
                pos=dict(x=round(q['x'],3),y=round(q['y'],3))
                points[k]=dict(ts=r['ts'],xy=pos,optical=q.get('optical'))
                stamps.append(r['ts'])
                if update:self.located[k]+=1
                meta.update(range_test='target',range_method=meta.get('lab_method') or 'stereo_body_trial',range_m=round(q['m'],3),boat_xy=pos)
            info[k]=meta
        # Keep only observed inputs for this tick. The API emits one coordinate.
        if stamps and max(stamps)-min(stamps)>120:
            for k,p in enumerate(points):
                if p and max(stamps)-p['ts']>120:
                    points[k]=None;info[k]['range_test']='time_skew'
                    info[k].pop('boat_xy',None);info[k].pop('range_m',None)
        self.publish(points,info)
        v.frame_log.manual(self.active,g)
    def publish(self,points,info):
        v=self.v;t=time.monotonic()
        if self.active is None or self.active!=v.current_task:return
        payload=dict(mode='manual',since_ms=self.active[2]//1000000,rows=points)
        v.put(v.OUT,json.dumps(payload,separators=(',',':'),allow_nan=False).encode())
        self.last_out=t
        if t-self.rate_start>=2:
            with self.guard:
                self.stats={key:[round(x/(t-self.rate_start),2) for x in vals] for key,vals in (('input_hz',self.ins),('inference_hz',self.done),('position_hz',self.located))}
                self.rate_start=t;self.done=[0]*3;self.ins=[0]*3;self.located=[0]*3
        if t-self.last_status>=.45 and self.active==v.current_task:
            self.last_status=t
            v.put(v.RUN/'views.json',json.dumps(dict(at_ms=time.time_ns()//1000000,model=v.model_state,preview_target='vessel',
                  task='manual',release_01='zws20261227-201320',release_02='zws20261227-185300',filter='MotionLock (01,02) / AdaptiveTargetFilter (03)',tracker='Dynamic01 (01) / DynamicLab (02) / ByteTrack (03)',views=info,preview_timing=self.stats),allow_nan=False).encode())
    def step(self,start):
        v=self.v
        if v.model_state=='ready':self.live.tick()
        while time.monotonic()-start<.076 and self.active==v.current_task:
            self.live.try_finish()
            time.sleep(.002)
        if time.monotonic()-self.last_out>XY_MAX_NS/1e9:self.publish([None]*3,[None]*3)
