import { primary } from '../backend/vessel_tracker.js';
import { stereoDiagnostics } from '../backend/relative_position_control.js';
import { VisualMotion, angle, body, local, minus, norm, poseAt, vector, wrap } from './visual_motion.js';
import { planRoute } from './visual_route.js';

const fresh=(t,now,age)=>Number.isFinite(t) && t>0 && t<=now && now-t<=age;
const zero={xy:[0,0],yaw:0,metric:false,epoch:'relative'};
const empty=()=>[null,null,null];

// Both live and recorded views enter via this interface. A feed from another
// task, model, worker generation or manual preview cannot update the lock.
export function readVesselViews({task,feed,stereo:s,now}) {
    if (!task?.owners?.includes('follow') || task.target_type!=='vessel' || !task.request_id ||
        !Number.isSafeInteger(task.generation) || task.worker_state!=='ready' || !task.model_id ||
        !(task.requested_at_ms>0 && task.requested_at_ms<=now)) return null;
    const live=feed?.request===task.request_id && feed.generation===task.generation &&
        fresh(feed.at,now,320) && Array.isArray(feed.views) && feed.views.length===3;
    const ok=s?.task_request_id===task.request_id && s.task_generation===task.generation && s.model_id===task.model_id;
    const left=ok?primary(s,live?feed.rect:null,now,320):null;
    if (left && s.track_id!=null) left.id=JSON.stringify([s.stream_epoch,s.track_id]);
    const views=[left,...[1,2].map(k=>live && feed.views[k]?.ts<=feed.at?feed.views[k]:null)];
    return {task,now,views,pose:live && feed.pose?.ts<=feed.at?feed.pose:null,
        ambiguous:ok && s.selection_reason==='ambiguous' && fresh(s.captured_at_ms,now,320)};
}

export class VisualVessel {
    constructor() { this.sequence=0; this.reset(); }
    reset() {
        this.key=null; this.time=0; this.poses=[]; this.high=[0,0,0]; this.output=null;
        this.clearLock();
    }
    clearLock() {
        this.motion=null; this.history=[]; this.fix=null; this.count=0; this.hits=0;
        this.ids=empty(); this.rayAt=0; this.blocked=false; this.minimum=null;
    }
    step(input,settings={}) {
        if (!input) { this.reset(); return this.read(0); }
        const {task,now,views,pose,ambiguous}=input;
        const key=JSON.stringify([task.request_id,task.generation,task.model_id]);
        if (key!==this.key || now<this.time || now-this.time>1000) this.reset();
        this.key=key; this.time=now;
        if (pose && fresh(pose.ts,now,320) && pose.ts>=task.requested_at_ms && vector(pose.xy)
            && Number.isFinite(pose.yaw) && pose.epoch!=null && pose.ts>(this.poses.at(-1)?.ts??0)) {
            const old=this.poses.at(-1);
            if (!old || pose.epoch!==old.epoch || pose.metric!==old.metric || pose.ts-old.ts>320 ||
                norm(minus(pose.xy,old.xy))>.16+.004*(pose.ts-old.ts)) {
                this.poses=[]; this.clearLock();
            }
            this.poses.push(pose);
            this.poses=this.poses.filter(p=>now-p.ts<1000);
        }
        if (this.poses.length && !fresh(this.poses.at(-1).ts,now,320)) {
            this.poses=[]; this.clearLock();
        }
        if (this.fix && now-this.fix.ts>400) this.clearLock();
        const latest=this.poses.at(-1)??zero;
        const candidates=[],raw=empty();
        let conflict=Boolean(ambiguous), missed=false;
        for (let k=0;k<3;k++) {
            const m=views[k];
            if (!m || !fresh(m.ts,now,320) || m.ts<task.requested_at_ms || m.predicted===true) continue;
            const pointOnly=m.kind==='published_xy' && vector(m.xy);
            if (!pointOnly && (!vector(m.box,4) || m.box[2]<=m.box[0] || m.box[3]<=m.box[1]
                || !Number.isFinite(m.score) || m.score<.6 || m.score>1)) continue;
            if (m.ambiguous) { conflict=true; continue; }
            const d=vector(m.xy)?norm(m.xy):null;
            if (d!==null && d<=6.5) {
                raw[k]=m.xy;
                if (!this.minimum || !fresh(this.minimum.ts,now,320) || d<this.minimum.d || (d===this.minimum.d && m.ts>this.minimum.ts))
                    this.minimum={d,ts:m.ts};
            }
            if (m.ts<=this.high[k] || m.ts<=(this.motion?.ts??0)) continue;
            this.high[k]=m.ts;
            if (m.id!=null && this.ids[k]!=null && m.id!==this.ids[k]) { conflict=true; continue; }
            const at=this.poses.length?poseAt(this.poses,m.ts):zero;
            if (!at) continue;
            const ray=vector(m.ray,4) && norm(m.ray.slice(0,2))<.32 && Math.abs(norm(m.ray.slice(2))-1)<.01;
            const pred=this.motion?.predict(m.ts);
            const origin=ray?local(m.ray.slice(0,2),at):null;
            const theta=ray?angle(m.ray.slice(2))+at.yaw:null;
            const err=pred && ray?Math.abs(wrap(angle(minus(pred.point,origin))-theta)):0;
            const edge=pointOnly?false:m.box[0]<100 || m.box[2]>1180;
            const sigma=(k===1?.10:k===2?.18:.24)+(d??0)*.025+(edge?.14:0);
            let p=d!==null && d>=.35 && d<=6.5 ? local(m.xy,at) : null;
            // Large 01 edge disparities can be several metres wrong. Keep only the ray.
            if (k===0 && edge || p && ray && Math.abs(wrap(angle(minus(p,origin))-theta))>.15) p=null;
            const residual=p && pred?norm(minus(p,pred.point)):0;
            const gate=pred?Math.min(1.25,.22+2.7*pred.sigma+1.35*(m.ts-this.motion.ts)/1000):0;
            if (pred && residual>gate) { p=null; missed=true; }
            if (pred && (err>.26 || !ray && !p)) { missed=true; continue; }
            if (!p && (!pred || !ray)) continue;
            candidates.push({k,m,at,origin,theta,p,sigma,rank:(p?2:0)+(m.score??0)-sigma-(now-m.ts)/450-residual*.4});
        }
        candidates.sort((a,b)=>b.rank-a.rank);
        const best=candidates[0];
        if (best?.p && candidates.slice(1).some(q=>q.p && Math.abs(q.m.ts-best.m.ts)<120 &&
            norm(minus(best.p,q.p))>.65+Math.min(.5,norm(best.m.xy)*.12))) conflict=true;
        if (conflict || (!best && missed)) { this.blocked=true; this.count=0; }
        else if (best) {
            const {k,m,at,p,sigma,origin,theta}=best;
            const pred=this.motion?.predict(m.ts);
            if (p) {
                const continuing=this.fix && m.ts-this.fix.ts<=320;
                this.count=continuing?this.count+1:1;
                if (!this.fix) this.id=++this.sequence;
                if (m.id!=null) this.ids[k]=m.id;
                this.motion=pred??new VisualMotion(p,m.ts,sigma);
                if (pred) this.motion.depth(p,sigma);
                this.fix={k,ts:m.ts,score:m.score,box:m.box,xy:m.xy,point:body(this.motion.point,at),
                    displayOnly:m.kind==='published_xy'};
                this.blocked=false;
                if (!continuing) this.history=[];
                // Keep a decimated, bounded trail of genuine depth fixes only.
                if (!this.history.length || m.ts-this.history.at(-1).ts>=100)
                    this.history.push({ts:m.ts,p:this.motion.point});
                this.history=this.history.filter(h=>m.ts-h.ts<10000);
            } else if (pred) {
                pred.bearing(origin,theta);
                this.motion=pred; this.rayAt=m.ts; this.count=0;
            }
        }
        const f=this.fix, projected=this.motion?.predict(now);
        const age=f?now-f.ts:null;
        const visible=projected && age<=400 && projected.sigma<.8;
        const mode=!visible?'lost':this.blocked?'conflict':this.rayAt>f.ts && now-this.rayAt<=320?'bearing':
            age>320 || this.rayAt>f.ts?'predicting':this.count<2?'confirming':'measured';
        const route=planRoute(this.history,latest,settings);
        const safety=this.minimum && fresh(this.minimum.ts,now,320)?this.minimum:null;
        const position=mode==='measured'?{frame:'body_frd',valid:true,right_m:f.point[0],forward_m:f.point[1],
            down_m:0,calibration_id:'manta-vessel-3cam-20261217'}:null;
        const observation=position && !f.displayOnly?{schema_version:1,sensor_id:'stereo-triple',source:'stereo',target_type:'vessel',
            stream_epoch:key,track_id:this.id,frame_id:String(f.ts),task_request_id:task.request_id,
            task_generation:task.generation,model_id:task.model_id,captured_at_ms:f.ts,status:'detected',
            depth_valid:true,model_confidence:f.score,position}:null;
        this.output={observation,visual:{ts:now,mode,raw,ageMs:age,measuredAt:f?.ts??null,camera:f?f.k+1:null,
            xy:visible?body(projected.point,latest):null,sigma:visible?projected.sigma:null,
            id:visible?this.id:null,odometry:latest.metric?'stereo':this.poses.length?'yaw':'none',
            route,safety,admitted:!!(observation && safety && safety.d>(settings.safety??.8) && route.active)}};
        return this.read(now);
    }
    read(now) {
        const current=this.output, f=current?.visual;
        if (!f || now<this.time || now-this.time>160 || f.measuredAt!=null && now-f.measuredAt>400)
            return {...stereoDiagnostics(null,now),visual:{mode:'lost',admitted:false,xy:null}};
        const age=f.measuredAt==null?null:now-f.measuredAt;
        const obs=age<=320 && current.observation?{...current.observation,age_ms:age}:null;
        const ok=!!(obs && f.admitted && fresh(f.safety?.ts,now,320));
        return {...stereoDiagnostics(obs,now,320),visual:{...f,ageMs:age,admitted:ok,
            mode:age>320 && f.mode==='measured'?'predicting':f.mode}};
    }
}
