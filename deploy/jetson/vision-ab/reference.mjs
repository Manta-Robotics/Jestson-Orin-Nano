import fs from 'node:fs';
import assert from 'node:assert/strict';
import {stereoPacket} from './lib/scripts/stereo_observation_producer.mjs';
import {PerceptionService} from './lib/backend/perception_service.js';
import {VisualVessel,readVesselViews} from './lib/sidecar/visual_vessel.js';
const read=s=>JSON.parse(fs.readFileSync(s+'.json'));
const cal=read('./adapter');
const pct=(values,p)=>[...values].sort((a,b)=>a-b)[Math.floor((values.length-1)*p)];
import {angle,wrap,norm,minus} from './lib/sidecar/visual_motion.js';
import {fileURLToPath} from 'node:url';
import path from 'node:path';
process.chdir(path.dirname(fileURLToPath(import.meta.url)));
function inputs(dir){
 const {start,duration,obs,readings}=read(dir+'ticks'),{samples}=read(dir+'side');
 const task={target_type:'vessel',request_id:'private',generation:2,owners:['follow'],requested_at_ms:start,model_id:'vessel',worker_state:'ready'};
 const p=new PerceptionService({maxAgeMs:500}), primary=new Map();
 let seq=0;
 for(const {raw,ok,at} of obs){
  const packet=stereoPacket(raw,cal,{sensorId:'stereo-front',modelId:'vessel',targetType:'vessel',streamEpoch:'offline',sequence:++seq,taskRequestId:'private',taskGeneration:2});
  const check=p.ingest(packet,at);
  assert.equal(ok,check.ok);
  if(ok)primary.set(raw.captured_at_ms,p.latest('stereo','vessel',at));
 }
 const feeds=new Map(samples.map(s=>[s.feed.at,s.feed]));
 const timeline=readings.filter(r=>r.t<duration*1000).map(r=>({now:start+r.t,regular:r.feedAt,event:r.event?.feedAt,left:r.leftTs}));
 return {task,start,duration,obs,samples,feeds,timeline,primary};
}

// Only the association cache is retained across compute latency. The measurement
// lifetime (320 ms) and display expiry (400 ms from the depth exposure) stay fixed.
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

function replay(data,features,{rescue=false,notice=false,hold=false,flow=false,lag=0,blackout=false}={}) {
    const {task,start,timeline,primary,obs,samples,feeds}=data;
    const tracker=hold?new LatencyTracker():new VisualVessel();
    const list=[],audit=[];
    // Preserve real inference completion order. The extra cost is measured on this PC.
    const queue=obs.filter(o=>o.ok).map(o=>{
        const ts=o.raw.captured_at_ms;
        const extra=rescue?features.stereo[ts-start]?.ms??0:0;
        return {ts,at:o.at+Math.ceil(extra)};
    }).sort((a,b)=>a.at-b.at);
    let i=0,j=0,left,latest,anchorRay,lastFix=-Infinity;
    for (const tick of timeline) {
        const {now}=tick,t=now-start;
        while(i<queue.length && queue[i].at+lag<=now) {
            const q=queue[i++];if(q.ts>(left??0))left=q.ts;
        }
        while(j<samples.length && samples[j].at+lag<=now) latest=samples[j++].feed;
        const feed=notice?(lag===0 && tick.event?feeds.get(tick.event):latest):feeds.get(tick.regular);
        const stereo=primary.get(rescue?left:tick.left);
        const blocked=blackout && t>=39000 && t<41200;
        const input=readVesselViews({task,now,feed:blocked?null:feed,stereo:blocked?null:stereo});
        const m=input.views[0];
        if(rescue && m) {
            const recovered=features.stereo[m.ts-start];
            if(recovered?.value && recovered.ready+lag<=t){
                const {value:q}=recovered;
                input.views[0]={...m,xy:q.xy,box:q.box,ray:q.ray,rescued:true};
            }
        }
        // Keep valid 02 / 03 depths unchanged. For missing depth hold just this
        // box until the local match has actually finished, never advance high[k] on it early.
        if(rescue) for(const k of [1,2]){
            const r=input.views[k];
            if(!r || r.xy)continue;
            const row=features.rigs[k][r.ts-start];
            if(!row || row.old)continue;
            if(row.ready+lag>t)input.views[k]=null;
            else if(row.value)input.views[k]={...r,xy:row.value.xy,ray:row.value.ray,rescued:true};
        }
        const status=tracker.step(input), v=status.visual;
        assert.ok(!status.visual.admitted);
        if(v.xy)assert.ok(v.ageMs<=400 && v.ageMs>=0);
        if(status.observation)assert.ok(v.ageMs<=320 && status.observation.captured_at_ms===v.measuredAt);
        if(blocked && t>=39400)assert.equal(v.xy,null);
        const f=tracker.fix,k=f?.k;
        if(f && f.ts>lastFix){
            const src=input.views[k];lastFix=f.ts;
            anchorRay=src?.ts===f.ts ? src.ray:null;
            audit.push({t,ts:f.ts-start,k,xy:xy(f.xy),ms:now-f.ts,refined:!!src?.rescued});
        }
        const ft=f?.ts-start;
        const fr=flow && v.xy && !blocked?features.flow[k][ft]?.findLast(z=>z.ready+lag<=t):null;
        const correction=fr?projectWithFlow(tracker,v,fr,anchorRay,now,start):null;
        let displayed=correction?.xy??xy(v.xy);
        const previous=list.at(-1);
        // A short radial filter affects only the displayed point. Never bridge a break, move a
        // bearing or modify the raw distance entering the validation and residual statistics.
        if (displayed && previous?.xy && previous.id===v.id && hold && norm(displayed)>.1) {
            const r=norm(displayed), alpha=Math.exp(-(t-previous.t)/85);
            const smooth=r+alpha*(norm(previous.xy)-r);
            displayed=xy(displayed.map(q=>q*smooth/r));
        }
        list.push({t,mode:v.mode,id:v.id??null,cam:v.camera??null,age:v.ageMs??null,
            measuredAt:v.measuredAt?v.measuredAt-start:null,xy:displayed,
            raw:xy(v.xy?f.xy:null),flow:correction?.i??null,flowCount:correction?.n??0});
    }
    return {list,audit,stats:summarize(list)};
}

export {inputs,replay};
