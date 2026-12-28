import {spawn} from 'node:child_process';
import {readFile,writeFile,rename} from 'node:fs/promises';
import {createInterface} from 'node:readline';
import {fileURLToPath} from 'node:url';
import path from 'node:path';
import {readVesselViews} from './lib/sidecar/visual_vessel.js';
import {LatencyTracker,projectWithFlow,xy} from './assist.mjs';
const root=path.dirname(fileURLToPath(import.meta.url));
const norm=a=>Math.hypot(...a);
const blank=()=>[null,null,null];
export function identity(task){
 if(!task?.owners?.includes('follow')||task.target_type!=='vessel'||task.worker_state!=='ready'||!task.request_id||!task.model_id||!Number.isSafeInteger(task.generation)||!(task.requested_at_ms>0))return null;
 return JSON.stringify([task.request_id,task.generation,task.model_id,task.requested_at_ms]);
}
export class Shadow{
 constructor(task,submit){
  this.id=identity(task);this.task=task;this.pending=blank();this.latest=blank();this.high=[0,0,0];
  this.flows=new Map();this.tracker=new LatencyTracker();this.submit=submit;
  this.counters=[0,1,2].map(()=>({boxes:0,paired:0,refined:0,added:0,flow:0,late:0,errors:0}));
 }
 accept(r,now){
  if(r.kind==='ready')return;
  const k=r.k,c=this.counters[k];if(!c)return;
  if(r.kind==='error'){c.errors++;return}
  if(r.kind==='flow'){
    if(!(r.ts<r.frame&&r.frame<=now&&now-r.ts<=400&&r.count>=5))return;
    this.flows.set(k+'-'+r.ts,{ready:now,ts:r.frame,ray:r.ray,lines:{length:r.count}});
    return;
  }
  const m=this.pending[k];
  if(!m||m.ts!==r.ts||r.kind!=='depth')return;
  this.pending[k]=null;
  if(now<m.ts||now-m.ts>320){c.late++;return}
  if(r.paired)c.paired++;
  let result=m;
  if(r.paired&&r.xy&&r.ray&&(!k||!m.xy)){
    result={...m,xy:r.xy,ray:r.ray,box:r.box,refined:true};
    c.refined++;if(!m.xy)c.added++;
  }
  if((this.latest[k]?.ts??0)<=m.ts)this.latest[k]=result;
 }
 ingest(data,feed,now){
  if(!this.id||identity(data.task)!==this.id)throw Error('session changed');
  const stereo=data.observations?.find(o=>o.source==='stereo'&&o.target_type==='vessel');
  const input=readVesselViews({task:data.task,now,feed,stereo});
  if(!input)throw Error('ineligible');
  this.ambiguous=input.ambiguous;
  if(input.ambiguous){this.pending=blank();this.latest=blank();this.flows.clear();return}
  for(const [k,m] of input.views.entries()){
    if(!m||m.predicted||m.ambiguous||!Number.isSafeInteger(m.ts)||m.ts<=this.high[k]||m.ts<this.task.requested_at_ms||now-m.ts>320||now<m.ts)continue;
    this.high[k]=m.ts;this.counters[k].boxes++;
    if(this.pending[k])this.latest[k]=this.pending[k];
    this.pending[k]={...m,queued:now};
    // 02 and 03 with current depth can go straight to the tracker while optical flow starts.
    if(k&&m.xy)this.latest[k]=m;
    if(!Array.isArray(m.box)||m.box.length!==4||!m.box.every(Number.isFinite)||!(m.score>=.6&&m.score<=1)){
        this.latest[k]=m;this.pending[k]=null;continue;
    }
    this.submit({k,ts:m.ts,box:m.box,score:m.score,xy:m.xy,size:k?null:[stereo.image.width,stereo.image.height]});
  }
 }
 tick(now){
  for(const [k,m] of this.pending.entries()){
    if(m&&(now-m.queued>=65||now-m.ts>=305)){
      this.latest[k]=m;this.pending[k]=null;this.counters[k].late++;
    }
  }
  for(const [k,v] of this.flows)if(now-v.ts>400)this.flows.delete(k);
  const views=this.latest.map(m=>m&&now-m.ts<=320&&m.ts<=now?m:null);
  const v=this.tracker.step({views,now,task:this.task,ambiguous:!!this.ambiguous,pose:null}).visual;
  const f=this.tracker.fix;
  if(f&&f!==this.fix){
    this.fix=f;this.anchor=views[f.k]?.ts===f.ts?views[f.k].ray:null;
  }
  const fr=f&&this.flows.get(f.k+'-'+f.ts);
  const correction=fr&&projectWithFlow(this.tracker,v,fr,this.anchor,now,0);
  let point=correction?.xy??xy(v.xy);
  if(correction)this.counters[f.k].flow++;
  const old=this.last;
  if(point&&old?.xy&&old.id===v.id&&norm(point)>.1){
    const r=norm(point),alpha=Math.exp(-(now-old.t)/85);
    point=xy(point.map(q=>q*(r+alpha*(norm(old.xy)-r))/r));
  }
  if(point&&!(v.ageMs>=0&&v.ageMs<=400&&point.every(Number.isFinite)))throw Error('expired');
  this.last={xy:point,id:v.id,t:now};
  return {mode:v.mode,xy:point,raw:point?xy(f.xy):null,cam:point?f.k+1:null,depth_at_ms:point?f.ts:null,
      age_ms:point?v.ageMs:null,flow_points:correction?.n??0,counters:this.counters};
 }
}
async function serve(){
 const dest=process.env.RUNTIME_DIRECTORY;
 if(!dest||!dest.endsWith('/manta-vision-ab'))throw Error('private runtime directory missing');
 const file=dest+'/status.json', version=path.basename(root);
 let shadow,child,record,fetching=false,writing=false,lastRead=0,lastWrite=0,reason='starting',epoch=0;
 function stop(cause){
   epoch++;const p=child;child=null;shadow=null;record=null;reason=cause;
   if(p)p.kill();
 }
 function begin(task){
   stop('waiting');
   const p=spawn('/usr/bin/python3',['-s','-B','-u','runtime.py'],{cwd:root,stdio:['pipe','pipe','inherit']});child=p;
   const model=new Shadow(task,m=>{if(p===child&&!p.stdin.destroyed&&p.stdin.writableLength<8192)p.stdin.write(JSON.stringify(m)+'\n')});
   shadow=model;
   createInterface({input:p.stdout}).on('line',line=>{
      if(p===child)try{model.accept(JSON.parse(line),Date.now())}catch{stop('decode_error')}
   });
   const fail=()=>{if(p===child)stop('worker_error')};
   p.stdin.on('error',fail);p.on('exit',fail);p.on('error',fail);
 }
 async function read(){
   if(fetching)return;
   fetching=true;lastRead=Date.now();
   const cycle=epoch;
   try{
     const r=await fetch('http://127.0.0.1:3000/api/perception/state',{signal:AbortSignal.timeout(240),redirect:'error',cache:'no-store'});
     if(!r.ok)throw Error('no input');
     const d=(await r.json()).data;
     if(cycle!==epoch)return;
     const id=identity(d.task);
     if(!id){stop('standby');return}
     if(id!==shadow?.id)begin(d.task);
     const current=shadow;
     let feed=null;
     try{const src=await readFile('/run/manta-stereo/vessel-tracks.json','utf8');if(src.length<=8192)feed=JSON.parse(src)}catch{}
     if(current!==shadow)return;
     record=Date.now();shadow.ingest(d,feed,record);
   }catch{stop('input_unavailable')}finally{fetching=false}
 }
 async function output(){
   const now=Date.now();
   if(shadow&&(now-record>280||record>now))stop('input_expired');
   if(now-lastRead>=(shadow?40:960)||now<lastRead)void read();
   if(writing||(!shadow&&now-lastWrite<950&&now>=lastWrite))return;
   writing=true;lastWrite=now;
   try{
     const row=shadow?shadow.tick(now):{mode:reason,xy:null};
     const state={version,at_ms:now,valid_until_ms:row.xy?Math.min(row.depth_at_ms+400,now+125):null,
       preview_only:true,admitted:false,uwb_input:false,units:'m',axes:['starboard','forward'],...row};
     await writeFile(file+'.tmp',JSON.stringify(state)+'\n',{mode:0o600});
     await rename(file+'.tmp',file);
   }catch(e){stop('output_error');console.error(e.name)}
   finally{writing=false}
 }
 process.on('SIGTERM',()=>{stop('stopped');process.exit(0)});
 await output();setInterval(output,50);
}
if(process.argv[1]&&path.resolve(process.argv[1])===fileURLToPath(import.meta.url))await serve();
