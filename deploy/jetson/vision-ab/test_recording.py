"""Device-only recorded-frame check using the exact 88-quality stream encoding."""
import sys,math,time,json,os
from pathlib import Path
from runtime import process,Chain,cv,np,root
from clipstream import stream
def load(src):return json.loads((root/src).read_bytes())
def tick():return time.perf_counter()*1000
def main():
    rec=Path.home()/'Pixhawk_RK3588/rk3588_control_system/recordings'
    specs=load('inputs.json');schedule=load('schedule.json')['times']
    ticks=load('test/ticks.json');start=ticks['start']
    meta=load('test/side.json')['samples'];rect=load('test/rectified.json')
    boxes=[{} for _ in range(3)]
    for r in ticks['obs']:
        q=r['raw']
        if not r['ok'] or q['status']!='detected':continue
        ts=q['captured_at_ms']-start
        boxes[0][ts]=dict(ts=ts,score=q['model_confidence'],box=q['image']['bbox_xyxy_px'],size=[640,360],published=r['at']-start,old=q['depth_valid'])
    for s in meta:
        for k in [1,2]:
            m=s['feed']['views'][k]
            if not m:continue
            ts=m['ts']-start
            boxes[k].setdefault(ts,dict(m,ts=ts,published=s['at']-start,old=bool(m['xy'])))
    assert list(map(len,boxes))==[67,152,104]
    rigs=[{}, {}, {}];flows=[{}, {}, {}];times=[]
    for k,spec in enumerate(specs):
        active=[];delays=[];flowcost=[];mapping=[];n=0
        for i,pts,pair in stream(rec/spec['dir']/spec['file'],spec['start'],spec['duration']):
            ts=round(schedule[k][i]*1e9)//1000000
            if ts>=52000:break
            if ts<0:continue
            n+=1
            active=[h for h in active if h[0].steps<6 and 0<ts-h[0].ts<=390]
            m=boxes[k].get(ts)
            if not active and not m:continue
            ok,jpg=cv.imencode('.jpg',pair,[cv.IMWRITE_JPEG_QUALITY,88]);assert ok
            startdecode=tick()
            img=cv.imdecode(jpg,cv.IMREAD_COLOR)
            decode=tick()-startdecode
            keep=[]
            for ch,ready in active:
                a=tick()
                v=ch.advance(ts,img)
                cost=tick()-a+decode
                if v is None:continue
                ready=max(ready,ts)+math.ceil(cost)
                flows[k][ch.ts].append(dict(v,ready=ready,lines=[0]*len(v['lines'])))
                flowcost.append(cost);keep.append((ch,ready))
            active=keep
            if not m:continue
            a=tick();out=process(k,m,img)
            cost=tick()-a+decode;delays.append(cost)
            ready=m['published']+math.ceil(cost)
            if k==0:
                expect=rect[str(ts+start)]
                mapping.append(max(abs(x-y) for x,y in zip(expect,out['box'])))
            v=out['value']
            if v:v.pop('pts')
            rigs[k][ts]=dict(out,ms=round(cost,3),ready=ready,old=m['old'],i=i)
            flows[k][ts]=[]
            if m['old'] or v:
                a=tick();ch=Chain(k,ts,img,out['box'])
                active.append((ch,ready+math.ceil(tick()-a)))
        assert set(rigs[k])==set(boxes[k])
        if mapping:assert max(mapping)<.25,max(mapping)
        metric=dict(cam=k+1,frames=n,boxes=len(boxes[k]),before=sum(q['old'] for q in rigs[k].values()),
            added=sum(not q['old'] and bool(q['value']) for q in rigs[k].values()),stereo_ms=np.percentile(delays,[50,95]).round(2).tolist(),
            flow_ms=np.percentile(flowcost,[50,95]).round(2).tolist())
        print(metric,flush=True);times.append(metric)
    output=dict(rigs=rigs,stereo=rigs[0],flow=flows,timing=times)
    Path(sys.argv[1]).write_text(json.dumps(output,allow_nan=False,separators=(',',':')))
if __name__=='__main__':main()
