import fs from 'node:fs';
import assert from 'node:assert/strict';
import {VesselTracker} from '../../backend/vessel_tracker.js';
import {uwbRelativeObservation} from '../../backend/relative_position_control.js';
const {clips,logs}=JSON.parse(fs.readFileSync('inputs.json'));
const T=1700000000000,rad=Math.PI/180;
function primary(e,task) {
    if(!e?.m) return null;
    const m=e.m, a=-67.6*rad, p=m.xy, x=p?p[0]+.184:0,y=p?p[1]+.184:0;
    // Express logged camera 01 body fixes as the worker's inverted optical XYZ for the adapter.
    const xyz=[.05921791/2-x*Math.cos(a)+y*Math.sin(a),0,x*Math.sin(a)+y*Math.cos(a)];
    const px=640-280*Math.tan(m.angle);
    return {source:'stereo',target_type:'vessel',sensor_id:'stereo-front',task_request_id:task.request_id,
        task_generation:task.generation,model_id:task.model_id,frame_id:'1-'+e.ts,model_confidence:m.score,
        captured_at_ms:T+e.ts,status:'detected',depth_valid:!!p,image:{width:1280,height:720,bbox_xyxy_px:[px-10,210,px+10,240]},
        position:p?{frame:'body_frd',valid:true,forward_m:xyz[2],right_m:-xyz[0],down_m:0,calibration_id:'stereo-front-mount-roll180-20261206'}:null,
        diagnostics:p?{frame:'camera_optical_rdf',xyz_camera_m:xyz}:null};
}
function replay({log,start,end,events},config={},delay=0,save=false) {
    const tracker=new VesselTracker(), obs=[null,null,null], rows=logs[log];
    let i=0,j=0,count=0,big=0,jumps=0,rawJump=0,last=null,old=null,frames=[],prior='lost',switches=0;
    const counts={tracking:0,bearing_range:0,uwb_only:0,predicting:0,lost:0};
    const task={request_id:'test',generation:1,owners:['follow'],target_type:'vessel',model_id:'vessel',requested_at_ms:T+start,worker_state:'ready'};
    for(let t=start;t<end;t+=50) {
        while(i<events.length && events[i].ready+delay<=t) {
            const e=events[i++];if(!obs[e.k]||obs[e.k].ts<e.ts)obs[e.k]=e;
        }
        while(j+1<rows.length && rows[j+1][0]<=t)j++;
        const [ts,d,b,yaw,status]=rows[j], now=T+t;
        const radio={online:true,fresh:d>0 && ts<=t,measurementUpdatedAt:T+ts,measurementStatus:status,distanceM:d,azimuthDeg:b,followBearingDeg:b,
            sensors:[{receiverId:1,tagId:1}],streamId:log};
        const uwb=uwbRelativeObservation(radio,{now,target:'vessel'});
        const feed={request:'test',generation:1,at:now,rect:{fx:280/1280,cx:.5,cy:360/1280,rotation:[[1,0,0],[0,1,0],[0,0,1]]},
            views:obs.map(e=>e?.m?{...e.m,ts:T+e.ts}:null)};
        const stereo=primary(obs[0],task);
        const z=tracker.step({uwb,now,stereo,radio,feed,task,config,attitude:{updatedAt:T+ts,yaw}}), tr=z.tracker, mode=tr.mode;
        const q=tr.display;
        if(prior!==mode && count)switches++;
        prior=mode;counts[mode]++;count++;
        if(mode==='predicting'||mode==='lost')assert.equal(z.observation,null);
        if(mode==='uwb_only')assert.deepEqual(z.observation,uwb);
        if(z.observation)assert.ok(z.observation.captured_at_ms<=now);
        if(q&&last&&Math.hypot(q.xM-last.xM,q.yM-last.yM)>.5)jumps++;
        if(z.result&&old&&Math.hypot(z.result.xM-old.xM,z.result.yM-old.yM)>.5)rawJump++;
        if(mode==='tracking'&&z.distanceDifferenceM>1)big++;
        last=q;old=z.result;
        if(save)frames.push({t:t-start,mode,cam:tr.camera,age:tr.ageMs,reason:z.reason,
            speed:z.targetBoat?.relativeSpeedMps??null,course:z.targetBoat?.relativeCourseDeg??null,x:q?-q.yM:null,y:q?.xM??null,rx:old?-old.yM:null,ry:old?.xM??null,radio:z.uwb.valid?[d*Math.sin(b*rad),d*Math.cos(b*rad)]:null,
            paths:obs.map(e=>e&&t-e.ts<450?e.path:null),boxes:obs.map(e=>e?.m&&t-e.ts<450?e.m.box:null),range:z.vision.distanceM,skew:z.skewMs});
    }
    if(save)fs.writeFileSync('trace-'+log+'.json',JSON.stringify(frames));
    return {log,count,...counts,big,jumps,rawJump,switches};
}
const summary=clips.map(c=>replay(c,{},0,true));
const scan=[10,15,20].flatMap(maxBearingDifferenceDeg=>[120,180,225].map(maxSkewMs=>({maxBearingDifferenceDeg,maxSkewMs,
    clips:clips.map(c=>replay(c,{maxBearingDifferenceDeg,maxSkewMs}))})));
const stress=clips.map(c=>replay(c,{},180));
const radio=Object.entries(logs).map(([log,rows])=>replay({log,start:rows[0][0],end:rows.at(-1)[0]+1,events:[]}));
fs.writeFileSync('report.json',JSON.stringify({summary,scan,stress,radio},null,2));
console.table(summary); console.table(stress);
console.table(scan.map(s=>[s.maxBearingDifferenceDeg,s.maxSkewMs,...['tracking','bearing_range','rawJump','jumps'].map(k=>s.clips.reduce((a,c)=>a+c[k],0))]));
