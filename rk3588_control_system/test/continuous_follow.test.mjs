import assert from 'node:assert/strict';
import fs from 'node:fs';
import test from 'node:test';
import vm from 'node:vm';
import { FollowAcquisition, missingPosition } from '../backend/follow_acquisition.js';
import { StereoFollowGap } from '../backend/stereo_follow_gap.js';
import { UwbSideFollowController } from '../backend/uwb_side_follow_jetson.js';
import { UwbFollowController } from '../backend/uwb_follow.js';
import { UwbAutoResume } from '../backend/uwb_auto_resume.js';
import { selectRelativeControlTelemetry, uwbRelativeObservation } from '../backend/relative_position_control.js';
import { evaluateUwbStereo } from '../backend/uwb_stereo_fusion.js';
import { CinematographySession } from '../backend/cinematography_session.js';
import { modeMiddleware } from '../backend/experiment_sources.js';

const code = fs.readFileSync(new URL('../backend/server.js', import.meta.url),'utf8');
function part(start, end) {
  const a = code.indexOf(start), b = code.indexOf(end, a+1);
  assert.ok(a >= 0 && b > a, start);
  return code.slice(a,b);
}
const handlers = [
  part('function idleUwbFollowResult(', 'function buildUwbTestSample('),
  part('function resetUwbHoldTransition(', 'function selectUwbTrackingMethod('),
  part('function requireUwbFollowStartClearance(', 'function sendUwbRelativeDrive('),
  part('function endFollowSession(', 'function mergeUwbTelemetry('),
  part("app.post('/api/uwb-follow/start'", "app.get('/api/motors'")
].join('\n');
const drain = () => new Promise(resolve => setImmediate(resolve));
function fixture(source='stereo', target='vessel') {
  let now=1000, visual=null;
  const task={target_type:target,request_id:'run1',generation:3,owners:[],worker_state:'ready'};
  const routes={}, writes=[];
  const t={armed:false,flightMode:'MANUAL',attitude:{updatedAt:now,yaw:0,yawRateDegS:0},
    pilotSteering:{ready:true,type:3},uwb:{}};
  const config={jetson_uwb_only:true,execution_mode:'relative_imu',auto_resume_after_uwb_timeout:false,
    uwb_timeout_ms:450,navigation_timeout_ms:700,safety_distance_m:0.3,following_distance_m:1,
    bearing_sign:1,bearing_scale:1,bearing_offset_deg:0};
  const box={
    app:{post:(path,fn)=>{routes[path]=fn;}}, Date:{now:()=>now}, setTimeout,
    UWB_FOLLOW_ENABLED:true,UWB_RELATIVE_IMU:true,UWB_USB_ENABLED:false,JETSON_UWB_ONLY:true,
    UWB_HOLD_ON_POSITION_LOSS:false, FollowAcquisition,missingPosition,
    followSession:null,uwbVisionService:{followSource:source,visionTarget:target},
    perceptionTasks:{getTask:()=>task,status:()=>task,release:()=>{task.owners=[];}},
    coordinateStereoDemand:()=>{task.owners=['follow'];},
    uwbFollowState:{active:false},uwbFollowTransitionBusy:false,uwbFollowTransitionId:0,
    uwbFollowMode:'rear',uwbTrackingMethod:'traditional',uwbFollowControlMode:'auto',
    systemState:{isConnected:true,telemetry:t},stereoFollowGap:new StereoFollowGap(),
    uwbFollowController:new UwbFollowController(config),uwbAutoResume:new UwbAutoResume(config),
    sharedUwbControlTelemetry:()=>selectRelativeControlTelemetry({now,source,target,maxAgeMs:450,
      telemetry:t,perception:{latest:()=>visual},fusion:evaluateUwbStereo({now,enabled:true,stereo:visual,
        uwb:uwbRelativeObservation(t.uwb,{now,target,maxAgeMs:450}),target})}),
    lastUwbPointApproach:{reset(){},update:({result})=>result}, intermittentUwbFollow:{reset(){}},
    uwbGpsDriftHold:{reset(){},track(){}}, experimentLive:{event(){},samples:new Map()},
    currentFollowBearing:()=>({}),sideReferenceSettings:()=>({}),emitDashboardState(){},addLog(){},
    startUwbTestLog(){},finishUwbTestLog(){},recordUwbTestSample(){},maintainUwbHoldingMode:()=>true,
    sendUwbFollowStop:reason=>writes.push(['neutral',reason]),
    disarmAndReturnManual:reason=>{writes.push(['disarm',reason]);t.armed=false;},
    sendMavlinkCommand:name=>{writes.push([name]);if(name==='ARM')t.armed=true;},
    sendUwbRelativeDrive:r=>{writes.push(['drive',r.throttlePercent,r.steeringDegrees]);return {safe:true,throttle:r.throttlePercent,steering:r.steeringDegrees};}
  };
  vm.runInNewContext(handlers,box);
  async function request(action,fields={}) {
    const reply={code:200,status(n){this.code=n;return this;},json(body){this.body=body;return body;}};
    await routes['/api/uwb-follow/'+action]({body:{continuous:true,expected_observation:{source,target},...fields}},reply);
    return reply;
  }
  async function tick(at, sensor=null, id='a', captured=at) {
    now=at; t.attitude.updatedAt=now;
    visual=['stereo','both','invalid'].includes(sensor) ? { source:'stereo',target_type:target,frame_id:'cam/'+captured,
      captured_at_ms:captured,task_request_id:task.request_id,task_generation:3,track_id:id,stream_epoch:'boot',
      sensor_id:'cam',model_id:target,model_confidence:0.98,status:'detected',
      position:sensor==='invalid'?null:{valid:true,frame:'body_frd',calibration_id:'c',forward_m:4,right_m:0,down_m:0}}:null;
    t.uwb=['uwb','both'].includes(sensor)?{online:true,fresh:true,measurementStatus:'trusted',measurementUpdatedAt:captured,
      distanceM:4,azimuthDeg:0,streamId:'boot',sensors:[{receiverId:1,tagId:id}]}:{};
    box.updateUwbFollow();await drain();
    return box.uwbFollowState;
  }
  return {box,t,task,tick,writes,request,arms:()=>writes.filter(([k])=>k==='ARM').length};
}

for (const [source,target,sensor] of [['stereo','vessel','stereo'],['stereo','swimmer','stereo'],
    ['stereo','swim_cap','stereo'],['stereo','face','stereo'],['uwb','swimmer','uwb'],
    ['uwb+vision','vessel','both'],['uwb+vision','swimmer','stereo'],['uwb+vision','swim_cap','uwb']]) {
  test(source+' / '+target+' via '+sensor+' waits, confirms, loses, reacquires, stops and stays stopped',async()=>{
    const f=fixture(source,target);
    const reply=await f.request('start');
    assert.equal(reply.code,202);assert.equal(reply.body.state.followRequested,true);
    assert.equal((await f.request('start')).body.alreadySearching,true);
    assert.equal((await f.tick(81000)).status,'searching_target');
    await f.tick(81100,'invalid');await f.tick(81200,sensor,'a',80000);
    await f.tick(81300,sensor);await f.tick(81400,sensor,'a',81300);
    assert.deepEqual(f.writes.map(w=>w[0]),['neutral']);
    assert.equal((await f.tick(81500,sensor)).active,true);
    assert.equal(f.arms(),1);
    await f.tick(81600,sensor);
    const before=f.writes.length;
    await f.tick(81700);await f.tick(82200);
    const waiting=await f.tick(240000);
    assert.equal(waiting.active,false);assert.equal(waiting.followRequested,true);assert.equal(f.t.armed,false);
    assert.equal(waiting.throttlePercent,0);assert.equal(waiting.steeringDegrees,0);
    assert.ok(f.writes.slice(before).every(([name])=>['neutral','disarm'].includes(name)));
    if(source!=='uwb')assert.deepEqual(f.task.owners,['follow']);
    await f.tick(240100,sensor);await f.tick(240200,sensor);
    assert.equal(f.arms(),2);
    await f.request('stop');await f.tick(240300,sensor);await f.tick(240400,sensor);
    assert.equal(f.arms(),2);assert.deepEqual(f.task.owners,[]);assert.equal(f.t.armed,false);
    assert.equal(f.box.uwbFollowState.followRequested,false);
  });
}
test('stop before detection or during startup cancels the only request',async()=>{
  for(const phase of ['waiting','switching']) {
    const f=fixture();await f.request('start');await f.tick(1100,'stereo');
    let release;
    if(phase==='switching'){
      f.box.waitForFollowTelemetry=()=>new Promise(resolve=>{release=resolve;});
      await f.tick(1200,'stereo');assert.equal(f.box.uwbFollowTransitionBusy,true);
    }
    await f.request('stop');release?.();await drain();
    await f.tick(1400,'stereo');await f.tick(1500,'stereo');
    assert.equal(f.arms(),0);assert.equal(f.box.followSession,null);
  }
});
test('loss during arming returns to disarmed search, never reusing a command',async()=>{
  const f=fixture();await f.request('start');await f.tick(1100,'stereo');
  const send=f.box.sendMavlinkCommand;
  f.box.sendMavlinkCommand=name=>{
    send(name);
    if(name==='ARM') f.box.sharedUwbControlTelemetry=()=>({guidanceSource:'unavailable'});
  };
  const state=await f.tick(1200,'stereo');
  assert.equal(state.status,'searching_target');assert.equal(state.followRequested,true);
  assert.equal(f.t.armed,false);assert.ok(!f.writes.some(([k])=>k==='drive'));
});
test('hardware faults, task replacement, and explicit disarm revoke search',async()=>{
  for(const fault of [f=>f.box.systemState.isConnected=false,f=>f.t.imuCalibration={active:true},
    f=>f.task.generation++,f=>f.t.pilotSteering.ready=false,f=>f.box.stopUwbFollow('operator_disarm')]){
    const f=fixture();await f.request('start');fault(f);await f.tick(1100,'stereo');await f.tick(1200,'stereo');
    assert.equal(f.arms(),0);assert.equal(f.box.followSession,null);assert.equal(f.box.uwbFollowState.followRequested,false);
  }
});
test('wrong source and different locked identity cannot start a drive',async()=>{
  for(const sensor of ['uwb','stereo']){
    const f=fixture(sensor);
    assert.equal((await f.request('start',{expected_observation:{source:'invalid'}})).code,409);
    await f.request('start');await f.tick(1100,sensor);await f.tick(1200,sensor);
    await f.tick(1300);await f.tick(2000);
    await f.tick(2100,sensor,'b');await f.tick(2200,sensor,'b');
    assert.equal(f.arms(),1);assert.equal(f.box.uwbFollowState.reason,'follow_target_changed');
    assert.equal(f.box.uwbFollowState.followRequested,true);
  }
});
test('accepted search resolves the mode request without claiming active motion or logging an error',()=>{
  const results=[],res={statusCode:202,json:body=>body};
  modeMiddleware({modeRequest:()=>1,actual:()=>false,modeOutcome:(...a)=>results.push(a)},()=>{})(
    {method:'POST',path:'/uwb-follow/start'},res,()=>res.json({success:true,searching:true,state:{continuousFollow:true}}));
  assert.equal(results[0][2],'accepted');
});
for(const reason of ['uwb_stale','stereo_unavailable'])test('cinema neutralizes, discards previous decision and waits indefinitely for '+reason,()=>{
  let now=1000,waiting=null;
  const writes=[];
  const session=new CinematographySession({clock:()=>now,blocker:()=>null,leaseMs:350,
    acquiring:()=>waiting,neutral:r=>writes.push(r),reset(){},event(){},camera:()=>true,
    openPolicy:()=>({close(){}}),releaseCamera(){},execute(){writes.push('drive');return {safe:true};}});
  session.start();session.ready=true;session.phase='running';session.decision={};session.decisionTime=now;
  session.nextFrameAt=Infinity;session.tick();waiting=reason;now+=50;session.tick();
  for(let i=0;i<120;i++){now+=1000;session.tick();}
  assert.equal(session.state().can_stop,true);assert.equal(session.decision,null);
  waiting=null;session.tick();assert.deepEqual(writes,['cinema_start','drive',reason]);
  session.stop();assert.equal(session.active,false);
});


for (const source of ['stereo','uwb','uwb+vision']) test('side follow also waits and can be cancelled for '+source,async()=>{
  const f=fixture(source);
  const side=new UwbSideFollowController({side_receiver_fov_half_deg:110,jetson_uwb_only:true,uwb_timeout_ms:450});
  side.setMode('side');
  f.box.uwbFollowController=side;f.box.uwbFollowMode='side';
  await f.request('start');await f.tick(81000);
  assert.equal(f.arms(),0);
  const sensor=source==='uwb+vision'?'both':source;
  await f.tick(81100,sensor);await f.tick(81200,sensor);
  assert.equal(f.arms(),1);
  const lost=await f.tick(81300);
  assert.equal(lost.followRequested,true);assert.equal(lost.active,false);assert.equal(f.t.armed,false);
  await f.request('stop');await f.tick(82000,sensor);await f.tick(82100,sensor);
  assert.equal(f.arms(),1);
});
test('an explicit ARM rejection is terminal, even with valid incoming samples',async()=>{
  const f=fixture();
  f.box.sendMavlinkCommand=(cmd,params)=>{
    f.writes.push([cmd]);
    if(cmd==='ARM')f.t.armCommand={action:'arm',result:2,reason:'rejected',requestId:params.requestId};
  };
  await f.request('start');await f.tick(1100,'stereo');const rejected=await f.tick(1200,'stereo');
  assert.equal(rejected.reason,'arming_rejected');assert.equal(rejected.followRequested,false);
  await f.tick(1300,'stereo');await f.tick(1400,'stereo');assert.equal(f.arms(),1);
});
