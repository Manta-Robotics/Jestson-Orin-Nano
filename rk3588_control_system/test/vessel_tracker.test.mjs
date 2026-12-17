import assert from 'node:assert/strict';
import test from 'node:test';
import {VesselTracker,primary} from '../backend/vessel_tracker.js';
import {selectRelativeControlTelemetry,uwbRelativeObservation} from '../backend/relative_position_control.js';
import {installUwbVisionApi} from '../backend/uwb_vision_service.js';
import {FollowAcquisition} from '../backend/follow_acquisition.js';
const task={target_type:'vessel',model_id:'m',request_id:'T',generation:5,requested_at_ms:500,worker_state:'ready',owners:['follow']};
function input(t=1000,x=.3,y=3) {
    const radio={online:true,fresh:true,measurementStatus:'trusted',distanceM:3,azimuthDeg:0,measurementUpdatedAt:t,sensors:[{receiverId:1,tagId:'boat'}]};
    const uwb=uwbRelativeObservation(radio,{target:'vessel',now:t});
    const m={ts:t,xy:x===null?null:[x,y],score:.85,ray:[0,0,.1,Math.sqrt(.99)],box:[300,200,440,265]};
    return {now:t,task,radio,uwb,feed:{at:t,request:'T',generation:5,views:[null,m,null]}};
}
const read=i=>new VesselTracker().step(i);
const control=(p,z)=>selectRelativeControlTelemetry({telemetry:{uwb:p.radio},source:'uwb+vision',fusion:z,now:p.now});
test('visual depth is the actual point, UI +left and body +right agree, safety takes shorter range',()=>{
    const z=read(input(1000,.3,2.65));
    assert.equal(z.tracker.mode,'tracking');assert.equal(z.result.yM,-.3);
    assert.equal(z.result.xM,2.65);assert.equal(z.tracker.camera,2);
    const t=control(input(),z);assert.ok(t.uwb.followBearingDeg>0);
    assert.equal(t.uwb.fusedSafetyDistanceM,Math.hypot(.3,2.65));
});
test('box only and inconsistent depth intersect the fresh range circle, near veto remains',()=>{
    for(const x of [null,.04]) {
        const z=read(input(1000,x,.7));assert.equal(z.tracker.mode,'bearing_range');
        assert.ok(Math.abs(z.result.distanceM-3)<1e-9);
        if(x)assert.ok(z.observation.safety_range.distance_m<1);
    }
});
test('camera age, task ownership, timestamp, confidence, ambiguity and skew gates',()=>{
    for(const mutate of [p=>p.feed.generation++,p=>p.feed.request='old',p=>p.feed.views[1].score=.59,
        p=>p.feed.views[1].ts++,p=>p.feed.views[1].ts-=226,p=>p.now+=321,p=>p.feed.views[1].xy=null,
        p=>p.task={...task,owners:['manual']},p=>p.task={...task,worker_state:'error'},p=>p.feed=null]) {
        const p=input();mutate(p);
        if(p.feed?.views[1]?.xy===null)p.feed.views[1].ray=[0,0,1,0];
        assert.equal(read(p).tracker.mode,'uwb_only');
    }
    const p=input(1000,.92,2.95);p.feed.views[2]={...p.feed.views[1],xy:[-.92,2.95]};
    assert.equal(read(p).reason,'ambiguous');
});
test('stale data and duplicates never renew timestamps, prediction has no command path',()=>{
    const a=new VesselTracker(),p=input();a.step(p);
    const v=a.step(input(1100,.4));const original=a.motion;
    a.step({...input(1100,.4),now:1150});assert.equal(a.motion,original);
    const q={now:1250,task};const coast=a.step(q);
    assert.equal(coast.tracker.mode,'predicting');assert.equal(coast.result,null);assert.ok(coast.tracker.display);
    assert.equal(control(q,coast).guidanceSource,'unavailable');
    assert.equal(a.step({...q,now:1500}).tracker.mode,'lost');
    assert.equal(v.result.measurementUpdatedAt,1100);
});
test('fallback uses latest accepted same-tag sample, never uses out-of-order or rejected radio',()=>{
    const a=new VesselTracker();a.step(input());
    const p=input(1100);p.feed=null;
    assert.deepEqual(a.step(p).observation,p.uwb);
    assert.equal(a.step({...input(1050),now:1150,feed:null}).observation,null);
    p.radio.measurementStatus='recovering';assert.equal(a.step({...p,now:1170}).observation,null);
    const bad=input(1200);bad.radio.sensors[0].tagId='other';
    assert.equal(a.step(bad).observation,null);assert.equal(a.step({...bad,now:1220}).observation,null);
    assert.equal(a.step({...bad,task:{...task,generation:6},now:1230}).tracker.mode,'uwb_only');
});
test('fresh depth during radio dropout needs a bounded association on the same secondary',()=>{
    const a=new VesselTracker(),p=input(1100,.32);p.uwb=null;
    assert.equal(read(p).observation,null);
    a.step(input());assert.equal(a.step(p).observation.source,'stereo');
    assert.equal(a.step({...input(1650),uwb:null}).observation,null);
});
test('legacy 01 optical mount fixed only with known profile, image-only ray uses inverse rectification',()=>{
    const s={source:'stereo',target_type:'vessel',sensor_id:'stereo-front',status:'detected',
        frame_id:'f',captured_at_ms:1000,model_confidence:.85,depth_valid:true,position:{valid:true,frame:'body_frd',
        calibration_id:'stereo-front-mount-roll180-20261206',forward_m:3,right_m:0,down_m:0},
        diagnostics:{frame:'camera_optical_rdf',xyz_camera_m:[0,0,3]},image:{width:1280,height:720,bbox_xyxy_px:[600,310,680,410]}};
    const q=primary(s,null,1010,320);assert.ok(q.xy[0]<-2.9&&q.xy[1]>0.9&&q.xy[1]<1.05);
    s.position.calibration_id='new';assert.equal(primary(s,null,1010,320).xy,null);
    s.depth_valid=false; const r=primary(s,{fx:.5,cx:.5,cy:360/1280,rotation:[[1,0,0],[0,1,0],[0,0,1]]},1010,320);
    assert.ok(r.ray[2]<-.92&&r.ray[3]>.37);
});
test('acquisition still requires two distinct measurements and rejects predictions',()=>{
    const a=new VesselTracker(),session=new FollowAcquisition({source:'uwb+vision',target:'vessel',task,now:800,maxAgeMs:500});
    const p=input(),q=input(1100);
    assert.equal(session.observe(control(p,a.step(p)),1000),'confirming_target');
    assert.equal(session.observe(control(p,a.step(p)),1020),'confirming_target');
    assert.equal(session.observe(control(q,a.step(q)),1100),'position_confirmed');
    const lost={now:1200,task};assert.equal(session.accepts(control(lost,a.step(lost)),1200),false);
});
test('mode isolation, read-only preview, idle never starts cameras',()=>{
    const routes={};const app={post:(k,h)=>routes[k]=h,get:()=>{}};
    const svc=installUwbVisionApi(app,{filename:'missing-test-fusion.json',clock:()=>1000,getInputs:()=>input(),getTaskState:()=>null});
    const choose=(source,vision_target)=>routes['/api/uwb-vision/follow-source']({body:{source,vision_target}},{json:x=>x});
    assert.equal(svc.guidance(1000),null);assert.equal(choose('uwb+vision','vessel').state.tracker.mode,'uwb_only');
    assert.equal(choose('uwb+vision','swimmer').state.tracker,undefined);
    assert.equal(choose('stereo','vessel').state.tracker,undefined);svc.stop();
    const a=new VesselTracker();a.preview(input());assert.equal(a.motion,null);
});
test('task-aware API: the real inverted primary can take over and cannot drive on delayed/manual observations',()=>{
    const routes={}; const app={post:(k,h)=>routes[k]=h,get:()=>{}};
    const p=input(); let t=1000;
    p.stereo={source:'stereo',target_type:'vessel',sensor_id:'stereo-front',model_id:'m',task_request_id:'T',task_generation:5,
        status:'detected',frame_id:'f',captured_at_ms:1000,model_confidence:.85,depth_valid:true,position:{valid:true,frame:'body_frd',
        calibration_id:'stereo-front-mount-roll180-20261206',forward_m:3,right_m:0,down_m:0},
        diagnostics:{frame:'camera_optical_rdf',xyz_camera_m:[0,0,3]},image:{width:1280,height:720,bbox_xyxy_px:[600,310,680,410]}};
    p.radio.distanceM=3.1;p.radio.azimuthDeg=-70;
    p.uwb=uwbRelativeObservation(p.radio,{now:t,target:'vessel'});
    const svc=installUwbVisionApi(app,{filename:'missing-test-fusion.json',clock:()=>t,getInputs:()=>p,getTaskState:()=>p.task});
    try {
        routes['/api/uwb-vision/follow-source']({body:{source:'uwb+vision',vision_target:'vessel'}},{json:x=>x});
        const both=svc.guidance(t);assert.equal(both.tracker.camera,1);assert.equal(both.status,'fused');
        assert.ok(both.observation.position.right_m < -2.9);
        p.uwb=null;t+=100;assert.equal(svc.guidance(t).observation.source,'stereo');
        t+=250;assert.equal(svc.guidance(t).observation,null);
        p.task={...task,owners:[]};assert.equal(svc.guidance(t).tracker.mode,'lost');
    } finally {svc.stop();}
});
test('one virtual vessel across modes and cameras; velocity, relative and ground course have different contracts',()=>{
    const a=new VesselTracker();let id,z,p;
    for (let t=1000;t<=5500;t+=100) {
        p=input(t,.2,.0005*(t-1000)+2.9);
        p.radio.distanceM=p.feed.views[1].xy[1];
        p.uwb=uwbRelativeObservation(p.radio,{now:t,target:'vessel'});
        if (t%200) { p.feed.views[2]=p.feed.views[1]; p.feed.views[1]=null; }
        p.attitude={yaw:0,updatedAt:t};p.followMode=t%200?'rear':'side';
        z=a.step(p);
        id??=z.targetBoat.id;
        assert.equal(control(p,z).targetBoat.id,id);
        assert.equal(z.targetBoat.speedMps,null);
        assert.equal(z.targetBoat.headingDeg,null);
    }
    assert.ok(z.targetBoat.history.length<=40 && z.targetBoat.history.length>=30);
    assert.ok(z.targetBoat.relativeSpeedMps>.3 && z.targetBoat.relativeSpeedMps<.7);
    const nav={velocity:{vx:0,vy:.5,updatedAt:5500},gps:{fixType:3,updatedAt:5500},ekf:{healthy:true,updatedAt:5500}};
    const ground=a.step({...p,nav});
    assert.ok(ground.targetBoat.courseDeg>40 && ground.targetBoat.courseDeg<50);
    assert.equal(a.step({...p,nav:{...nav,gps:{fixType:1}}}).targetBoat.courseDeg,null);
    const gap=a.step({task,now:5600});assert.equal(gap.targetBoat.id,id);
    assert.equal(gap.targetBoat.position,null);assert.equal(control({now:5600},gap).targetBoat,undefined);
});
