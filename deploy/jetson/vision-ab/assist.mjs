import { VisualVessel } from './lib/sidecar/visual_vessel.js';
import { angle, wrap, norm, minus } from './lib/sidecar/visual_motion.js';
class LatencyTracker extends VisualVessel {
    step(input,settings) {
        this.retain=false;
        if(this.fix && input && !input.pose && !input.ambiguous && input.now>=this.time) {
            const age=input.now-this.fix.ts;
            const next=input.views.filter(m=>m?.xy && m.ts>this.fix.ts && input.now-m.ts<=320);
            this.retain=age>400 && age<=640 && (!next.length || next.some(m=>m.ts-this.fix.ts<=320));
        }
        const result=super.step(input,settings);
        this.retain=false;
        return result;
    }
    clearLock(){ if(!this.retain || this.key===null) super.clearLock(); }
}

const round=x=>Number.isFinite(x)?Number(x.toFixed(4)):null;
const xy=p=>p?.map(round)??null;
function summarize(list) {
    const count={},locks=new Set(),fixes=new Set();
    let cut=null, longest=0,jumps=0,prev,flow=0,shown=0,visibleStart=null,streak=0;
    for(const f of list) {
        count[f.mode]=(count[f.mode]??0)+1;
        if(f.flow)flow++;
        if(f.xy){
            if(prev?.xy && norm(minus(f.xy,prev.xy))>.5)jumps++;
            if(cut!==null)longest=Math.max(longest,f.t-cut);
            cut=null;locks.add(f.id);fixes.add(f.measuredAt);shown++;
            visibleStart??=f.t;streak=Math.max(streak,f.t-visibleStart);
        }else{cut??=f.t;visibleStart=null;}
        prev=f;
    }
    return {ticks:list.length,shown,...count,depths:fixes.size,locks:locks.size,flow,jumps,longest:Math.max(longest,cut===null?0:52000-cut),streak};
}

function projectWithFlow(tracker,v,frame,anchorRay,now,start) {
    // Correct ray direction on a temporary prediction only. No synthetic depth
    // and no changes to the posterior/velocity or the last true capture time.
    if(!frame || !anchorRay || frame.ready>now-start || frame.ts+start<=tracker.motion.ts
       || now-start-frame.ts>220 || !v.xy || v.mode==='conflict' || v.ageMs>400) return null;
    const f=tracker.fix, origin=frame.ray.slice(0,2);
    const delta=wrap(angle(frame.ray.slice(2))-angle(anchorRay.slice(2)));
    const bearing=angle(minus(f.point,origin))+delta;
    const estimate=tracker.motion.predict(start+frame.ts);
    if(!estimate || Math.abs(delta)>.35 || Math.abs(wrap(bearing-angle(minus(estimate.point,origin))))>.25)return null;
    estimate.bearing(origin,bearing);
    const current=estimate.predict(now);
    if(!current || norm(minus(v.xy,current.point))>.45 || current.sigma>.8)return null;
    return {xy:xy(current.point),i:frame.ts,n:frame.lines.length};
}


export {LatencyTracker,projectWithFlow,xy,summarize};
