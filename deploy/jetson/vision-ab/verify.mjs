import fs from 'node:fs';
import assert from 'node:assert/strict';
import {inputs,replay} from './reference.mjs';
import {Shadow,identity} from './live.mjs';
import {summarize} from './assist.mjs';
const d=inputs('test/'),f=JSON.parse(fs.readFileSync(process.argv[2]));
const a=replay(d,f), b=replay(d,f,{rescue:true,notice:true,hold:true,flow:true});
assert.equal(a.stats.shown,350);
assert.equal(a.stats.measured,31);
assert.equal(identity({...d.task,owners:[]}),null);
assert.equal(identity({...d.task,target_type:'swimmer'}),null);
const {task,start,timeline,primary,obs,samples}=d;
const queue=[],list=[];
let i=0,j=0,latest,stereo,now;
const shadow=new Shadow(task,m=>{
 const k=m.k,ts=m.ts-start,r=f.rigs[k][ts],q=r?.value;
 if(!r)throw Error('missing camera input '+k+' '+ts);
 const at=now+Math.ceil(r.ms);
 queue.push({at,p:{kind:'depth',k,ts:m.ts,paired:true,box:r.box,xy:q?.xy,ray:q?.ray}});
 for(const fr of f.flow[k][ts]??[])queue.push({at:Math.max(at,fr.ready+start),p:{kind:'flow',k,ts:m.ts,frame:fr.ts+start,ray:fr.ray,count:fr.lines.length}});
 queue.sort((a,b)=>a.at-b.at);
});
for(const tick of timeline){
 now=tick.now;
 while(queue.length&&queue[0].at<=now){const e=queue.shift();shadow.accept(e.p,e.at)}
 while(i<obs.length&&obs[i].at<=now){const o=obs[i++];if(o.ok)stereo=primary.get(o.raw.captured_at_ms)}
 while(j<samples.length&&samples[j].at<=now)latest=samples[j++].feed;
 shadow.ingest({task,observations:stereo?[stereo]:[]},latest,now);
 const out=shadow.tick(now);
 if(out.xy)assert.ok(out.age_ms>=0&&out.age_ms<=400);
 if(out.mode==='measured')assert.ok(out.age_ms<=320);
 list.push({...out,t:now-start,id:shadow.tracker.id,flow:out.flow_points>0,measuredAt:out.depth_at_ms});
}
const stats=summarize(list);
for(const c of shadow.counters)assert.ok(c.paired&&c.flow&&c.errors===0);
assert.ok(stats.shown>a.stats.shown&&stats.measured>a.stats.measured);
assert.equal(shadow.tick(now+450).xy,null);
const report={timing:f.timing,A:a.stats,B:b.stats,polled:stats,counters:shadow.counters};
console.log(JSON.stringify(report,null,2));
if(process.argv[3])fs.writeFileSync(process.argv[3],JSON.stringify(report,null,2));
