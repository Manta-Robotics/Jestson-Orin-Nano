import {turn,observeTarget,guidancePoint,targetSnapshot} from './virtual_vessel.js';
import { readFile } from 'node:fs/promises';
import { validRelativeObservation } from './relative_position_control.js';
import { uwbMeasurementUntrusted, uwbTargetIdentity } from './uwb_quality.js';
import { FUSION_DEFAULTS } from '../frontend/js/uwb-vision-core.js';

const RAD = Math.PI / 180;
const finite = Number.isFinite;
const vector = (a,n) => Array.isArray(a) && a.length === n && a.every(finite);
const fresh = (ts, now, limit) => finite(ts) && ts > 0 && ts <= now && now-ts <= limit;
const length = p => Math.hypot(...p);
const separation = (a,b) => Math.hypot(a[0]-b[0],a[1]-b[1]);
const az = p => Math.atan2(p[0],p[1])/RAD;
const wrap = a => ((a+540)%360+360)%360-180;
const toXY = p => [p.right_m,p.forward_m];
const body = ([x,y]) => ({frame:'body_frd',valid:true,right_m:x,forward_m:y,down_m:0,calibration_id:'manta-vessel-3cam-20261217'});
const result = (xy,ts,source) => ({valid:true,source,distanceM:length(xy),bearingDeg:-az(xy),
    xM:xy[1],yM:-xy[0],measurementUpdatedAt:ts});
const eligible = t => t?.target_type === 'vessel' && t.owners?.includes('follow') &&
    t.request_id && Number.isSafeInteger(t.generation) && t.requested_at_ms > 0 && t.worker_state === 'ready';

// Read only while follow owns the vessel detector. Losing the file cannot keep its last point alive.
export function vesselFeed() {
    let pending=false, feed=null, last=-Infinity;
    return (now,task) => {
        if (!eligible(task)) { feed=null; return null; }
        if (!pending && (now-last >= 35 || now < last)) {
            pending=true;
            last=now;
            readFile('/run/manta-stereo/vessel-tracks.json','utf8')
                .then(s => { feed=s.length<8192 ? JSON.parse(s) : null; })
                .catch(() => { feed=null; }).finally(() => { pending=false; });
        }
        return feed;
    };
}

// The installed legacy extrinsic rotates the inverted sensor but places 01 on the bow.
// Use the measured optical XYZ and the physical left mount only for this exact profile.
export function primary(s, rect, now, life) {
    if (s?.sensor_id !== 'stereo-front' || s.source!=='stereo' || s.target_type!=='vessel' ||
        s.status!=='detected' || s.selection_reason==='ambiguous' || !fresh(s.captured_at_ms,now,life)) return null;
    const a=-67.6*RAD, base=turn([.05921791/2,0],a).map(x=>x-.184);
    let xy=null, ray=null;
    const xyz=s.diagnostics?.xyz_camera_m;
    if (s.depth_valid && validRelativeObservation(s,now,life) &&
        s.position.calibration_id==='stereo-front-mount-roll180-20261206' &&
        s.diagnostics?.frame==='camera_optical_rdf' && vector(xyz,3) && xyz[2]>0) {
        const d=turn([-xyz[0],xyz[2]],a);
        xy=[base[0]+d[0],base[1]+d[1]];
        ray=[...base,...d.map(x=>x/length(d))];
    } else if (s.depth_valid===false && rect && vector(s.image?.bbox_xyxy_px,4)
            && Array.isArray(rect.rotation) && rect.rotation.length===3 && rect.rotation.every(v=>vector(v,3))
            && rect.fx>.1 && rect.fx<2 && [rect.fx,rect.cx,rect.cy].every(finite)) {
        const {width:w,bbox_xyxy_px:[l,t,r,b]}=s.image;
        const u=((l+r)/2/w-rect.cx)/rect.fx, v=((t+b)/2/w-rect.cy)/rect.fx;
        const [x,,z]=rect.rotation.map(row=>row[0]*u+row[1]*v+row[2]);
        if (z>0) ray=[...base,...turn([-x/Math.hypot(x,z),z/Math.hypot(x,z)],a)];
    }
    return {ts:s.captured_at_ms,score:s.model_confidence,xy,ray,box:s.image?.bbox_xyxy_px,frame:s.frame_id};
}

function atRange(ray,r) {
    if (!vector(ray,4)) return null;
    const [x,y,u,v]=ray;
    if (Math.hypot(x,y)>.31 || Math.abs(Math.hypot(u,v)-1)>.001) return null;
    const dot=x*u+y*v, q=r*r-x*x-y*y+dot*dot;
    const z=Math.sqrt(q)-dot;
    return z>0 ? [x+u*z,y+v*z] : null;
}

export class VesselTracker {
    reset() {
        this.epoch=null; this.identity=null; this.motion=null; this.match=null;
        this.lastRadio=0; this.lastViews=[0,0,0]; this.now=0; this.lastPrimary=null; this.seen={}; this.headings=[]; this.blocked=false;
    }
    constructor() { this.reset(); }
    // UI reads cannot confirm a target or feed repeated frames into the controller.
    preview(input) { return Object.assign(new VesselTracker(),this).step(input); }

    step({uwb,radio={},stereo:s,task,feed,attitude,nav,now,config={},maxAgeMs=1000}) {
        const c={...FUSION_DEFAULTS,...config};
        const vl=Math.min(320,c.visionTimeoutMs,maxAgeMs), ul=Math.min(450,c.uwbTimeoutMs,maxAgeMs);
        const active=eligible(task);
        const key=active ? JSON.stringify([task.request_id,task.generation,task.model_id]) : 'idle';
        const rejected=radio.rejectionReason==='target_identity_changed';
        if (this.epoch!==key || now<this.now) this.reset();
        this.epoch=key; this.now=now;
        const yaw=fresh(attitude?.updatedAt,now,300) && finite(attitude.yaw) ? attitude.yaw*RAD : null;
        if (yaw!==null && attitude.updatedAt>(this.headings.at(-1)?.ts??0))
            this.headings=[...this.headings.filter(a=>a.ts>=now-800),{ts:attitude.updatedAt,yaw}].slice(-32);
        const headingAt=ts=>yaw===null ? null : this.headings.reduce((a,b)=>
            Math.abs(b.ts-ts)<Math.abs(a.ts-ts)?b:a,{ts:now,yaw}).yaw;
        const id=uwbTargetIdentity(radio);
        const admitted=!rejected && !uwbMeasurementUntrusted(radio) && uwb?.source==='uwb'
            && uwb.target_type==='vessel' && validRelativeObservation(uwb,now,ul);
        if (active && (rejected || (admitted && this.identity!==null && this.identity!==id))) this.blocked=true;
        const changed=this.blocked;
        const u=admitted && !changed && uwb.captured_at_ms>=this.lastRadio ? uwb : null;
        const up=u && toXY(u.position), r=u && length(up);
        if (u) { this.identity=id; this.lastRadio=u.captured_at_ms; }
        const ok=active && !changed && !rejected && feed?.request===task.request_id && feed.generation===task.generation
            && fresh(feed.at,now,vl) && Array.isArray(feed.views) && feed.views.length===3;
        const primaryOK=active && !changed && !rejected && s?.task_request_id===task.request_id
            && s?.task_generation===task.generation && s.model_id===task.model_id;
        const views=[primaryOK ? primary(s,ok && feed.rect,now,vl) : null,ok && feed.views[1],ok && feed.views[2]];
        const options=[];
        let reason='vision_unavailable', diagnostic=null;
        const high=[...this.lastViews];
        for (let k=0;k<3;k++) {
            const m=views[k];
            if (!m || !fresh(m.ts,now,vl) || m.ts<task.requested_at_ms || m.ts<high[k]
                || (k && m.ts>feed.at) || !finite(m.score) || m.score<Math.max(.6,c.minConfidence) || m.score>1
                || !vector(m.box,4) || m.box[2]<=m.box[0] || m.box[3]<=m.box[1]) continue;
            high[k]=m.ts;
            const point=vector(m.xy,2) && length(m.xy)>=.35 && length(m.xy)<=6.5 ? m.xy : null;
            const skew=u ? Math.abs(m.ts-u.captured_at_ms) : null;
            const delta=point && u ? Math.abs(r-length(point)) : null;
            const cameraYaw=headingAt(m.ts);
            const reference=u ? turn(up,(headingAt(u.captured_at_ms)??0)-(cameraYaw??0)) : null;
            const angle=point && u ? wrap(az(point)-az(reference)) : null;
            const row={k,m,point,skew,delta,angle};
            diagnostic??=row;
            if (!u) {
                // Independent depth is allowed for the admitted primary worker. A secondary
                // camera must retain a recent radio-associated, spatially continuous track.
                if (!point || point[1]<=0 || m.score<.70 || rejected || changed) continue;
                const prior=this.match;
                const continuity=prior && prior.k===k && m.ts>=prior.ts && now-prior.ts<=400
                    && separation(point,prior.xy)<=.32+1.7*(m.ts-prior.ts)/1000;
                if ((k || this.identity) && !continuity) continue;
                if (k===0 && this.lastPrimary && this.lastPrimary!==JSON.stringify([s.stream_epoch,s.track_id])) continue;
                options.push({...row,xy:point,depth:true,rank:1+m.score});
                continue;
            }
            if (skew>Math.min(225,c.maxSkewMs)) { reason='unsynchronized'; continue; }
            const limit=Math.min(20,c.maxBearingDifferenceDeg);
            const depth=point && delta<=Math.min(c.maxDistanceDifferenceM,Math.max(.45,Math.min(1,.24*r)))
                && Math.abs(angle)<=limit;
            const xy=depth ? point : atRange(m.ray,r);
            if (!xy || Math.abs(wrap(az(xy)-az(reference)))>limit) { reason='bearing_conflict'; continue; }
            const innovation=this.motion && now-this.motion.at<350 ?
                separation(turn(xy,cameraYaw??0),this.motion.p) : 0;
            if (innovation>1.25 && separation(xy,up)>.6) { reason='track_jump'; continue; }
            const rank=(depth?3:0)+m.score-(now-m.ts)/500-Math.abs(wrap(az(xy)-az(reference)))/40
                - (depth?delta*.5:0) + (this.motion?.cam===k ? .13 : 0);
            options.push({...row,xy,depth:Boolean(depth),rank});
        }
        this.lastViews=high;
        options.sort((a,b)=>b.rank-a.rank);
        let best=options[0];
        if (best && options.slice(1).some(b=>b.depth===best.depth && separation(best.xy,b.xy)>.7+.15*length(best.xy))) {
            reason='ambiguous'; best=null;
        }
        let observation=u, mode=u?'uwb_only':'lost', cam=null;
        if (best) {
            const {k,m,xy,depth}=best;
            cam=k;
            mode=depth?'tracking':'bearing_range';
            reason=depth?'vision_first':best.point?'range_disagreement':'depth_missing';
            const frame=m.frame || ('vessel-'+k+'-'+m.ts);
            const image=k ? {width:1280,height:720,bbox_xyxy_px:m.box} : s.image;
            if (u) {
                const at=Math.min(u.captured_at_ms,m.ts);
                observation={...u,source:'uwb+vision',sensor_id:'uwb-stereo-fusion',model_id:task.model_id,
                    task_request_id:task.request_id,task_generation:task.generation,frame_id:frame,
                    image_captured_at_ms:m.ts,captured_at_ms:at,image,model_confidence:m.score,position:body(xy),
                    safety_range:{distance_m:Math.min(r,length(xy),best.point?length(best.point):Infinity),captured_at_ms:at},
                    contributors:{uwb_frame_id:u.frame_id,uwb_captured_at_ms:u.captured_at_ms,
                        stereo_frame_id:frame,stereo_captured_at_ms:m.ts}};
                if (depth) {
                    this.match={k,ts:m.ts,xy};
                    if (!k) this.lastPrimary=JSON.stringify([s.stream_epoch,s.track_id]);
                }
            } else {
                if (this.match?.k===k && m.ts>this.match.ts) this.match={k,ts:m.ts,xy};
                observation=k===0 ? {...s,position:body(xy)} : {schema_version:1,source:'stereo',target_type:'vessel',
                    sensor_id:'vessel-'+k,task_request_id:task.request_id,task_generation:task.generation,
                    model_id:task.model_id,status:'detected',depth_valid:true,frame_id:frame,captured_at_ms:m.ts,
                    model_confidence:m.score,image,position:body(xy)};
            }
        }
        if (rejected || changed) reason='target_identity_changed';
        const at=observation?.captured_at_ms;
        const xy=observation && toXY(observation.position);
        const inputKey=mode+':'+cam;
        const stamp=best ? best.m.ts : at;
        const freshMeasurement=xy && (stamp>(this.seen[inputKey]??0) ||
            (mode==='bearing_range' && u.captured_at_ms>(this.seen.range??0)));
        if (freshMeasurement) {
            this.seen={...this.seen,[inputKey]:stamp};
            if (mode==='bearing_range') this.seen.range=u.captured_at_ms;
            this.motion=observeTarget(this.motion,{id:active ? task.request_id+'-'+task.generation : 'radar',
                xy,at,yaw:headingAt(stamp),cam,now,key:inputKey,source:mode});
        }
        const h=this.motion;
        const age=h ? now-h.at : Infinity;
        const coast=!observation && age>=0 && age<400 && !rejected && !changed;
        if (coast) { mode='predicting'; reason='display_only'; }
        if (!observation && !coast) { this.motion=null; this.match=null; }
        const dt=h ? Math.min((now-h.arrival)/1000,.24) : 0;
        const projected=h && age<=450 && (coast || observation) ?
            turn(h.p.map((x,i)=>x+dt*h.v[i]),-(yaw??h.yaw??0)) : xy;
        const velocity=projected && h && age<=450 ? turn(h.v,-(yaw??h.yaw??0)) : [0,0];
        const position=xy && guidancePoint(h,xy,at,inputKey,observation.source==='uwb+vision');
        if (position && position!==xy) {
            observation.measured_position=observation.position;
            observation.position=body(position);
            observation.safety_range.distance_m=Math.min(observation.safety_range.distance_m,length(position));
        }
        const targetBoat=targetSnapshot(this.motion,{now,yaw,nav,position,projected,coast,at});
        const d=best || diagnostic;
        const v=d?.point;
        const expiry=best ? Math.min(best.m.ts+vl,u?u.captured_at_ms+ul:Infinity) : u?u.captured_at_ms+ul:coast?h.at+400:now;
        return {enabled:true,evaluatedAt:now,reason,targetBoat,status:best?(u?'fused':'stereo_only'):u?'uwb_only':'waiting',
            observation:observation??null,result:observation?result(toXY(observation.position),at,observation.source):null,
            uwb:{valid:Boolean(u),ageMs:u?now-u.captured_at_ms:null,distanceM:r??null,bearingDeg:up?-az(up):null},
            vision:{valid:Boolean(best?.depth),modelId:task?.model_id??null,ageMs:d?now-d.m.ts:null,
                distanceM:v?length(v):null,bearingDeg:v?-az(v):null,confidence:d?.m.score??null},
            visionContribution:best?.depth?1:0,skewMs:d?.skew??null,distanceDifferenceM:d?.delta??null,bearingDifferenceDeg:d?.angle==null?null:-d.angle,
            tracker:{mode,camera:cam===null?null:cam+1,ageMs:at?now-at:coast?age:null,ttlMs:Math.max(0,expiry-now),
                display:projected?result(projected,h?.at??at,coast?'prediction':observation.source):null,velocity}};
    }
}
