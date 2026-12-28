import {turn} from './virtual_vessel.js';
import {watch} from 'node:fs';
import {readFile} from 'node:fs/promises';
import path from 'node:path';

const PI=Math.PI;
const arc=a=>Math.atan2(Math.sin(a),Math.cos(a));
const radius=p=>Math.hypot(...p);
const angle=p=>Math.atan2(...p);
const polar=(a,r)=>[Math.sin(a)*r,Math.cos(a)*r];
const clip=(v,k)=>Math.max(-k,Math.min(k,v));

// One reader per active follow task. The directory is watched because the
// producer replaces the file by rename. Polling remains available on watch error.
export function watchFeed(eligible,file='/run/manta-stereo/vessel-tracks.json') {
    let watcher,epoch,feed,busy=false,again=false,last=-Infinity,generation=0;
    function stop(){
        ++generation;
        watcher?.close(); watcher=null; epoch=null; feed=null;
        busy=false; again=false; last=-Infinity;
    }
    async function load(){
        if(busy){again=true;return;}
        busy=true;
        const token=generation;
        try {
            const s=await readFile(file,'utf8');
            if(token!==generation)return;
            const next=s.length<8192?JSON.parse(s):null;
            if(!next || next.request!==epoch.request || next.generation!==epoch.generation || !Number.isFinite(next.at))feed=null;
            else if(!feed || next.at>=feed.at)feed=next;
        }catch{if(token===generation)feed=null;}
        finally{
            if(token===generation){
                busy=false;
                if(again){again=false;void load();}
            }
        }
    }
    function reader(now,task){
        if(!eligible(task)){if(epoch)stop();return null;}
        if(epoch?.request!==task.request_id || epoch?.generation!==task.generation || now<last){
            stop();
            epoch={request:task.request_id,generation:task.generation};
            const token=generation;
            try{
                watcher=watch(path.dirname(file),{persistent:false},(_,name)=>{
                    if(token===generation && (!name || name===path.basename(file)))void load();
                });
                watcher.on('error',()=>{if(token===generation){watcher?.close();watcher=null;}});
            }catch{watcher=null;}
        }
        if(now-last>=(watcher?120:35)){last=now;void load();}
        return feed;
    }
    reader.stop=stop;
    return reader;
}

// Use only attitude samples already received. Interpolate along the short
// arc even when yaw wraps at north. Never invent a turn outside the buffer.
export function yawAt(history,ts){
    const i=history.findIndex(p=>p.ts>=ts);
    const b=history[i],a=i<0?history.at(-1):history[i-1];
    if(b?.ts===ts)return b.yaw;
    if(a && b && b.ts-a.ts<=300)
        return a.yaw+arc(b.yaw-a.yaw)*(ts-a.ts)/(b.ts-a.ts);
    const near=!a || (b && b.ts-ts<ts-a.ts)?b:a;
    return near && Math.abs(near.ts-ts)<=150?near.yaw:null;
}
export function rotateTo(p,from,to){
    return from==null || to==null || from===to?p:turn(p,from-to);
}
export function closestRadio(rows,ts,now,ttl){
    let best=null;
    for(const row of rows){
        if(row.ts>now || now-row.ts>ttl)continue;
        if(!best || Math.abs(row.ts-ts)<=Math.abs(best.ts-ts))best=row;
    }
    return best;
}

// Transport an accepted camera fix with measured beacon range change only.
// Reject implausible deltas; never extrapolate the controller from a velocity.
export function compensate(xy,depth,sample,latest,stamp,from,to){
    const p=rotateTo(xy,from,to);
    const dt=(latest.ts-sample.ts)*.001;
    if(dt<=0 || latest.ts<=stamp)return p;
    const dr=radius(latest.xy)-radius(sample.xy);
    const fraction=clip((latest.ts-stamp)/(latest.ts-sample.ts),1);
    const delta=depth ? (Math.abs(dr)<=.08+dt*1.8?dr*fraction:0) : dr;
    return !delta?p:polar(angle(p),Math.max(.1,radius(p)+delta));
}

// The bearing guard is evaluated once per real observation. A first large
// excursion has limited leverage. A distinct, consistent fix releases the guard.
// A short interpolation toward the accepted measurement also spans sensor
// switches. It never advances past the fix or changes a measurement timestamp.
export function updateGuide(prev,{xy,yaw,now,stamp,cam,key,radioTs,at}){
    const absolute=angle(xy)+(yaw??0), r=radius(xy);
    const init={now,stamp,cam,key,radioTs,at,yaw,angle:absolute,r,measured:absolute,
        goal:absolute,flag:'direct'};
    if(!prev || now-prev.now>360 || now<prev.now || (prev.yaw==null)!==(yaw==null))
        return init;
    const same=key===prev.key && stamp===prev.stamp && radioTs===prev.radioTs;
    if(same && prev.now===now)return prev;
    const dt=Math.min(.12,(now-prev.now)*.001);
    const diff=arc(absolute-prev.angle),step=arc(absolute-prev.measured);
    const handoff=prev.key!==key;
    const scale=Math.max(.55,Math.min(prev.r,r));
    const shift=2*Math.abs(Math.sin(diff/2))*scale;
    const consistent=Math.abs(step)<.44 && Math.abs(diff-step)>.13 && diff*(diff-step)>0;
    const spike=cam==null && !consistent && Math.abs(step)>.22 && shift>.45;
    const flag=same ? prev.flag : spike ? 'bearing_spike' : handoff ? 'handoff' : consistent ? 'confirmed' : 'smooth';
    const goal=same?prev.goal:spike?prev.angle+clip(diff*.085,.14/scale):absolute;
    const da=arc(goal-prev.angle);
    const confirmed=flag==='confirmed';
    const gain=1-Math.exp(-dt/(confirmed ? .052 : handoff ? .095 : .073));
    // A sustained innovation increases the available correction rate,
    // never an instantaneous reset. Rate is in m/s along the bearing arc.
    const rate=confirmed ? 5+Math.min(4.5,8*Math.abs(da)) : 4.2;
    const correction=clip(da*gain,rate*dt/scale);
    const dr=clip((r-prev.r)*gain,dt*3.2);
    if(cam==null && shift<=.305 && Math.abs(r-prev.r)<.13 && flag!=='bearing_spike')return init;
    return {...init,angle:prev.angle+correction,r:prev.r+dr,flag,goal};
}
export function guidePoint(guide,xy,yaw){
    if(guide.flag==='direct' && guide.yaw===yaw)return xy;
    return polar(guide.angle-(yaw??0),guide.r);
}
