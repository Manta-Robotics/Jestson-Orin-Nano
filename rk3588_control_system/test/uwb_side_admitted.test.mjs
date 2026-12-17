import test from 'node:test';
import assert from 'node:assert/strict';
import { UwbSideFollowController } from '../backend/uwb_side_follow_jetson.js';
import { SmoothedUwbOutput } from '../backend/uwb_smoothed_output.js';
import { TraditionalManualPropulsion } from '../backend/traditional_manual_propulsion.js';

const rad = Math.PI / 180;
const shared = new SmoothedUwbOutput();
function setup() {
  const controller = new UwbSideFollowController({
    jetson_uwb_only:true, side_receiver_fov_half_deg:180, bearing_sign:-1, bearing_scale:1, bearing_offset_deg:0,
    uwb_timeout_ms:450, safety_distance_m:.3, prediction:{max_target_speed_mps:3, measurement_noise_m:.12},
    relative_throttle_limit_percent:90, relative_steering_limit_deg:18,
  });
  controller.setMode('side', 1, 90, 30);
  return controller;
}
function fix(c, i, { x = 3 + .04*i, y = 1, raw, angle, tag = 5, age = 0, stamp = 10000+100*i,
  yaw = 0, bad = {}, sensor = {}, rawSeries } = {}) {
  const now = stamp + age;
  const distanceM = Math.hypot(x,y);
  const azimuthDeg = yaw - Math.atan2(y,x)/rad;
  const z = raw ?? distanceM;
  const rawObservation = {at:stamp, distanceM:z, azimuthDeg:angle??azimuthDeg, tagId:tag};
  const packet = {source:'USB_SERIAL', filter:'responsive_smoother', streamId:17,
    measurementStatus:'trusted', online:true, fresh:true, updatedAt:stamp, measurementUpdatedAt:stamp,
    relativeXM:distanceM*Math.cos(azimuthDeg*rad), relativeYM:distanceM*Math.sin(azimuthDeg*rad),
    distanceM, azimuthDeg, smoothing:{ready:true}, transport:{connected:true}, activeReceiverIds:[1],
    sensors:[{receiverId:1, tagId:tag, valid:true, fresh:true, rawObservation, ...sensor}]};
  const u = {...shared.controlView(shared.view(packet,now)), ...bad};
  const frames = (rawSeries ?? Array(9).fill(z)).map((d,j,a)=>({at:stamp-25*(a.length-j-1),
    accepted:true,receiver:1,stream:17,tag,distanceM:d,rawAzimuthDeg:rawObservation.azimuthDeg}));
  const uwb = c.zoneMeasurement(u, frames, now);
  const telemetry = {armed:true,flightMode:'MANUAL',pilotSteering:{ready:true,type:3},positionSource:'uwb',
    attitude:{yaw,yawRateDegS:0,updatedAt:now},uwb};
  return {now,connected:true,telemetry};
}
function start() {
  const c = setup();
  let q;
  for(let i=0;i<=22;i++) {
    q=c.update(fix(c,i));
    c.trackApplied(q.throttlePercent,q.steeringDegrees);
  }
  assert.equal(q.reason,'side_tracking');
  assert.notEqual(q.effectiveSide,null);
  return c;
}
function stopped(r) {
  assert.equal(r.throttlePercent,0);
  assert.equal(r.steeringDegrees,0);
  assert.notEqual(r.slewToNeutral,true);
}
test('a plausible shared range and a 10 metre USB spike never alternate as control inputs',()=>{
  const c=start(), side=c.referenceSettings().effectiveSide;
  for(let i=23;i<=48;i++) {
    const input=fix(c,i,{raw:i%2?18.39:8.08, angle:i%2?93:-140});
    const r=c.update(input), u=input.telemetry.uwb;
    assert.equal(r.reason,'side_tracking');
    assert.equal(r.distanceM,Math.hypot(3+.04*i,1));
    assert.ok(Math.abs(r.bearingDeg + u.azimuthDeg)<1e-6);
    assert.ok(Math.abs(c.relativeVelocity.x-.4)<1e-6);
    assert.equal(r.effectiveSide,side);
    assert.equal(c.lastSample.at,input.now);
  }
});
test('raw movement alone, vessel rotation alone, a position step and a stationary tag cannot launch',()=>{
  for (const mode of ['raw','yaw','step','still','slow']) {
    const c=setup();
    for(let i=0;i<38;i++) {
      const q=c.update(fix(c,i,{x:mode==='step'&&i>12?4:mode==='slow'?3+.01*i:3,
        yaw:mode==='yaw'?i*1.2:0,raw:mode==='raw'?2+.05*i:undefined}));
      stopped(q);
      assert.equal(q.effectiveSide,null);
    }
  }
});
test('a single bad admitted fix cannot steer, accelerate, contaminate the fit or authorize reconnect',()=>{
  const c=start(), {targetCourseDeg,flank,lastPoweredSample,velocityUpdatedAt}=c;
  const before=structuredClone(c.history), samples=structuredClone(c.zoneMotion.samples);
  const q=c.update(fix(c,23,{x:16,y:-5}));
  assert.equal(q.reason,'side_reacquiring');
  assert.equal(q.throttlePercent,0);
  assert.equal(q.steeringDegrees,0);
  c.trackApplied(2,0);
  assert.equal(c.lastPoweredSample,lastPoweredSample);
  assert.equal(c.velocityUpdatedAt,velocityUpdatedAt);
  assert.deepEqual(c.history,before);
  assert.deepEqual(c.zoneMotion.samples,samples);
  assert.equal(c.targetCourseDeg,targetCourseDeg);
  assert.equal(c.flank,flank);
  assert.equal(c.update(fix(c,24)).reason,'side_tracking');
  assert.ok(Math.abs(c.relativeVelocity.x-.4)<1e-6);
});
test('repeated outliers expire the course and require independent reacquisition',()=>{
  const c=start();
  for(let i=23;i<=26;i++){
    const q=c.update(fix(c,i,{x:13}));
    assert.equal(q.throttlePercent,0);
    assert.equal(q.steeringDegrees,0);
  }
  assert.equal(c.motionConfirmed,false);
  assert.equal(c.velocityUpdatedAt,null);
  assert.equal(c.lastPoweredSample,null);
  for(let i=27;i<48;i++) stopped(c.update(fix(c,i,{x:13})));
});
test('repeated clock cannot renew motion or give stale thrust, and replay cannot move the target',()=>{
  const c=start(), before=c.velocityUpdatedAt;
  const a=c.update(fix(c,22,{age:210}));
  stopped(a);
  assert.equal(c.velocityUpdatedAt,before);
  const changed=c.update(fix(c,22,{age:230,x:8}));
  stopped(changed);
  assert.equal(changed.reason,'side_measurement_replayed');
  const d=start();
  const stale=d.update(fix(d,22,{age:451}));
  stopped(stale);
  assert.equal(stale.reason,'uwb_waiting_position');
  stopped(d.update(fix(d,28)));
});
for (const [label,args] of Object.entries({
  'partial raw veto':{sensor:{rawDistanceM:.22,rawDistanceUpdatedAt:12300}},
  'full raw veto':{raw:.29}, 'raw uncertainty margin':{raw:.38}, 'filtered proximity':{x:.31,y:0,raw:4},
  'transport lost':{bad:{transport:{connected:false}}}, 'expired':{age:460}, 'offline':{bad:{online:false}},
  'tag change':{tag:42}, 'stream change':{bad:{streamId:99}},
  'quarantined':{sensor:{occlusionDiagnostics:{state:'quarantined'}}},
  'rejected':{bad:{measurementStatus:'rejected'}}, 'future time':{age:-1}
})) test('immediate neutral even after a velocity gap: '+label,()=>{
  const c=start();
  c.update(fix(c,22,{age:70}));
  const input=fix(c,23,args);
  const q=c.update(input);
  stopped(q);
  const driver=new TraditionalManualPropulsion();
  driver.reset(12000);
  driver.update({...input,now:12100,result:{safe:true,followMode:'side',throttlePercent:35,steeringDegrees:0}});
  const command=driver.update({...input,result:q});
  assert.equal(command.throttle,0);
  assert.equal(command.steering,0);
});
test('a sustained raw approach can only veto propulsion, one distant bad packet cannot trigger it',()=>{
  const c=start();
  const a=fix(c,23,{rawSeries:[1,1,1,1,.65,1,1,1,1]});
  assert.equal(c.update(a).reason,'side_tracking');
  const b=fix(c,24,{raw:.69,rawSeries:[.8,.79,.78,.77,.75,.74,.72,.71,.69]});
  const q=c.update(b);
  assert.equal(q.reason,'holding_distance');
  stopped(q);
});
test('same-time and foreign frames cannot manufacture side-change or closing evidence',()=>{
  const c=start(), input=fix(c,23),u=input.telemetry.uwb;
  const last={at:12300,stream:17,tag:5,receiver:1,accepted:true,distanceM:.5};
  const frames=[last,last,{...last,tag:6,at:12280},{...last,at:12270,stream:16},{...last,at:12305},
    {...last,at:12260,accepted:false},{...last,at:12250,receiver:2}];
  const q=c.zoneMeasurement(u,frames,12300);
  assert.equal(q.zoneSamples,1);
  assert.equal(q.closingGuard,false);
  assert.equal(q.measurementUpdatedAt,u.measurementUpdatedAt);
  assert.equal(q.distanceM,u.distanceM);
});
test('slow, continuous motion above the minimum is acquired, never before the configured interval',()=>{
  const c=setup();
  for(let i=0;i<8;i++) stopped(c.update(fix(c,i,{x:3+.022*i})));
  let q;
  for(let i=8;i<=15;i++) q=c.update(fix(c,i,{x:3+.022*i}));
  assert.equal(q.reason,'side_tracking');
});
test('backward clock, missing receiver and stale sensor cannot coast on an old course',()=>{
  for(const args of [{stamp:12199},{bad:{activeReceiverIds:[7]}},{sensor:{fresh:false}}]){
    const c=start();
    const q=c.update(fix(c,23,args));
    stopped(q);
    assert.equal(c.motionConfirmed,false);
  }
});
test('projected approach holds at neutral across a brief clear interval, physical veto discards lock',()=>{
  const c=start();
  const q=c.update(fix(c,23,{rawSeries:[.81,.80,.79,.78,.76,.75,.72,.71,.69]}));
  assert.equal(q.approachBraking,true);
  for(let i=24;i<=26;i++) stopped(c.update(fix(c,i)));
  assert.equal(c.update(fix(c,27)).reason,'side_tracking');
  stopped(c.update(fix(c,28,{raw:.25})));
  assert.equal(c.motionConfirmed,false);
  stopped(c.update(fix(c,29)));
});
test('noisy raw range cannot mimic a sustained closing trend',()=>{
  const c=start();
  for(let i=23;i<=40;i++){
    const q=c.update(fix(c,i,{rawSeries:[.95,.96,.98,.91,.99,.98,.81,.79,.78]}));
    assert.equal(q.reason,'side_tracking');
  }
});
