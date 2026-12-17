import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import vm from 'node:vm';
import { UwbSideFollowController, FOLLOW_MODES } from '../backend/uwb_side_follow_jetson.js';

function controller() {
  const c = new UwbSideFollowController({bearing_sign:-1, bearing_scale:1, bearing_offset_deg:0,
    safety_distance_m:.3, uwb_timeout_ms:450, side_receiver_fov_half_deg:180,
    side_follow:{distance_m:1,angle_deg:90,angle_tolerance_deg:30}});
  c.setMode('side');
  return c;
}
function sample(c, i, y, heading = 1, moving = true) {
  const now=10000+i*100, x=moving?(i-12)*.04*heading:0;
  return c.update({ now, connected:true, telemetry:{
    armed:true, flightMode:'MANUAL', pilotSteering:{ready:true,type:0},
    attitude:{yaw:0,yawRateDegS:0,updatedAt:now},
    uwb:{online:true,fresh:true,measurementStatus:'trusted',measurementUpdatedAt:now,
      distanceM:Math.hypot(x,y),azimuthDeg:-Math.atan2(y,x)*180/Math.PI,
      activeReceiverIds:[1],sensors:[{receiverId:1,tagId:44,valid:true}]}
  }});
}
test('jetson exposes two profiles and no side reference until motion is confirmed',()=>{
  assert.deepEqual(FOLLOW_MODES,['rear','side']);
  const c=controller();
  for(let i=0;i<22;i++){
    const r=sample(c,i,1,1,false);
    assert.equal(r.followMode,'side');
    assert.equal(r.effectiveSide,null);
    assert.equal(r.desiredBearingDeg,null);
    assert.equal(r.bearingErrorDeg,null);
    assert.equal(r.throttlePercent,0);
  }
});
for(const y of [-1,1]) for(const heading of [1,-1]){
  test('selects nearest flank using confirmed course, y='+y+' course sign='+heading,()=>{
    const c=controller(),sign=y*heading;
    let r;
    for(let i=0;i<=18;i++)r=sample(c,i,y,heading);
    assert.equal(r.reason,'side_tracking');
    assert.equal(r.followMode,'side');
    assert.equal(r.effectiveSide,sign===1?'left':'right');
    assert.equal(r.desiredBearingDeg,90*sign);
    assert.equal(r.sideFormation.effectiveSide,r.effectiveSide);
    const pos={x:0,y},lead={x:-heading*.75,y:0};
    for(let i=0;i<3;i++)c.chooseFlank(13000+100*i,lead,pos,true);
    assert.equal(c.referenceSettings().desiredBearingDeg,sign*90);
    c.chooseFlank(13300,lead,pos,true);
    assert.equal(c.referenceSettings().desiredBearingDeg,-sign*90);
    assert.equal(c.referenceSettings().effectiveSide,sign===1?'right':'left');
    assert.equal(c.followMode,'side');
    c.startPositionRecovery(13400);
    assert.equal(c.referenceSettings().desiredBearingDeg,-sign*90);
    c.reset();
    assert.equal(c.referenceSettings().effectiveSide,null);
    assert.equal(c.referenceSettings().desiredBearingDeg,null);
  });
}
test('one auto-side button, mode-only live request, and no forced flank on mode selection',async()=>{
  const html=readFileSync(new URL('../frontend/mobile-preview-kimi-k26.html',import.meta.url),'utf8');
  assert.deepEqual(Array.from(html.matchAll(/data-follow-profile="(\w+)"/g),m=>m[1]),['rear','side']);
  assert.doesNotMatch(html,/data-follow-mode|lastSideFollowMode/);
  const sent=[];
  const scope={window:{},console,Date,performance,AbortController,setTimeout,clearTimeout,setInterval,clearInterval,
    fetch:async(url,opts)=>{sent.push([url,JSON.parse(opts.body)]);return {ok:true,json:async()=>({success:true,state:{followMode:'side'}})}}};
  vm.runInNewContext(readFileSync(new URL('../frontend/js/manta-app-transport.js',import.meta.url),'utf8'),scope);
  const t=scope.window.MantaAppTransport;
  await t.create('live').setUwbFollowMode('side');
  assert.deepEqual(sent,[['/api/uwb-follow/mode',{mode:'side'}]]);
  const mock=t.create('mock');
  const {state}=await mock.setUwbFollowMode('side');
  assert.equal(state.desiredBearingDeg,null);
  assert.equal(state.effectiveSide,null);
  assert.equal(state.active,false);
  assert.equal((await mock.startUwbFollow()).state.followMode,'side');
  assert.equal((await mock.stopUwbFollow()).state.effectiveSide,null);
});
