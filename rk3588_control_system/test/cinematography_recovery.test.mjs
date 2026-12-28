import assert from 'node:assert/strict';
import test from 'node:test';
import { CinematographySession } from '../backend/cinematography_session.js';

async function fixture(t, first=40) {
  let now=1000, cb, seq=0;
  const ctl={block:null, missing:null, owner:true, link:{}, seq:first, at:now, frame:null};
  const sent=[], output=[], events=[];
  const s=new CinematographySession({
    clock:()=>now, leaseMs:500, defaultVisionEnabled:false, blocker:()=>ctl.block,
    isAttitudeGap:r=>r==='age', acquiring:()=>ctl.missing,
    recoveryFeedback:()=>({link:ctl.link,sequence:ctl.seq,at:ctl.at}),
    ownerConnected:()=>ctl.owner,
    camera:()=>true, releaseCamera(){}, reset(){}, pauseDrive(){},
    event:(k,d)=>events.push([k,d]), neutral:r=>output.push(r),
    frame:async()=>ctl.frame ?? {id:'a/'+ ++seq,epoch:'a',sequence:seq,timeMs:now,jpeg:'jpeg'},
    openPolicy(c){cb=c; return {send:f=>sent.push(f),close(){}};},
    execute(d){output.push(d.intentId);return {safe:true};}
  });
  s.start(); clearInterval(s.timer); cb.ready('test'); t.after(()=>s.stop());
  const tick=async(at,block=null,seq=null)=>{
    now=at;ctl.block=block;
    if(seq!=null){ctl.seq=seq;ctl.at=now;}
    s.tick();await Promise.resolve();await Promise.resolve();
  };
  function reply(f,intentId,extra={}) {
    cb.sample({type:'sample',frameId:f.frameId,timeMs:f.timeMs,
      decision:{mode:'move',intentId,observationFrameId:f.frameId,observationTimeMs:f.timeMs}, ...extra});
  }
  await tick(1000);reply(sent[0],1);await tick(1050);
  assert.equal(output.at(-1),1);
  return {s,tick,ctl,sent,output,reply,events};
}

test('short A8 gap waits for distinct packets, post-gap frame and decision and a final tick',async t=>{
  const {s,tick,sent,output,reply,events}=await fixture(t,65534);
  await tick(1200); const retired=sent.at(-1);
  await tick(1350,'age');
  assert.equal(s.state().recovery?.source,'gimbal_age');
  assert.equal(s.state().can_resume,false);assert.equal(s.state().can_stop,true);
  assert.equal(s.canLeadWithBeacon,false);assert.equal(output.at(-1),'age');
  assert.throws(()=>s.resume('old')); assert.throws(()=>s.setVision(true));
  await tick(1400,null,65535);await tick(1450,null,65535);
  assert.equal(sent.length,2);
  await tick(1500,null,0);
  const f=sent.at(-1);assert.equal(f.resetWindow,true);
  assert.equal(s.state().recovery.stage,'verifying');
  reply(retired,99); assert.equal(s.decision,null);
  reply(f,2);assert.equal(s.phase,'starting');assert.equal(output.at(-1),'age');
  await tick(1550);
  assert.equal(output.at(-1),2);assert.equal(s.phase,'running');
  assert.equal(s.state().recovery,null);
  assert.equal(s.state().last_recovery.outcome,'recovered');
  assert.equal(s.state().last_recovery.duration_ms,200);
  assert.deepEqual(events.filter(([k])=>k.startsWith('recovery_')).map(([k])=>k),['recovery_start','recovery_end']);
  s.clock=()=>9600;assert.equal(s.state().last_recovery,null);
});

test('a frozen stream never revives cached imagery and cannot stretch the one-second deadline',async t=>{
  const {s,tick,sent,output,ctl}=await fixture(t);
  ctl.frame={id:'a/1',sequence:1,timeMs:1000,epoch:'a',jpeg:'cache'};
  await tick(1400);await tick(1800);await tick(2050,null,48);
  assert.equal(s.state().recovery?.source,'decision_age');
  await tick(2150,null,49);await tick(2250,null,50);
  await tick(2450,null,52);await tick(2650,null,54);await tick(2850,null,56);await tick(3050,null,58);
  assert.equal(sent.length,1);assert.equal(s.phase,'paused');
  assert.equal(s.state().last_recovery.outcome,'manual');
  const id=s.state().pause_id;assert.ok(id);ctl.frame=null;await tick(3100,null,59);
  assert.equal(s.phase,'paused');assert.equal(output.filter(Number.isInteger).at(-1),1);
  s.resume(id);assert.throws(()=>s.resume(id));
});

test('another gap during verification discards the new request without renewing the deadline',async t=>{
  const {s,tick,sent,reply,output}=await fixture(t);
  await tick(1350,'age');await tick(1450,null,41);await tick(1550,null,42);
  const retired=sent.at(-1);
  await tick(1900,'age');reply(retired,8);await tick(1950,null,43);
  assert.equal(s.state().recovery.remaining_ms,400);
  await tick(2050,null,44);reply(sent.at(-1),9);await tick(2350);
  assert.equal(s.phase,'paused');assert.equal(output.filter(Number.isInteger).at(-1),1);
});

for(const fault of ['operator','owner','disarm','imu_stale','tag','lease','epoch','link','packet_regression']) {
  test('no automatic output after '+fault,async t=>{
    const {s,tick,ctl,reply,sent,output}=await fixture(t);
    await tick(1350,'age');await tick(1450,null,41);
    if(fault==='epoch') ctl.frame={id:'b/2',epoch:'b',sequence:2,timeMs:1550,jpeg:'jpeg'};
    await tick(1550,null,42);
    if(fault==='operator') s.stop();
    if(fault==='owner') ctl.owner=false;
    if(fault==='tag') ctl.missing='uwb_stale';
    if(fault==='link') ctl.link={};
    reply(sent.at(-1),9);
    await tick(fault==='lease'?2100:1600,['disarm','imu_stale'].includes(fault)?fault:null,fault==='packet_regression'?39:43);
    assert.ok(['idle','fault','paused'].includes(s.phase),s.phase);
    assert.equal(s.state().recovery,null);
    assert.equal(output.filter(Number.isInteger).at(-1),1);
  });
}

test('old asynchronous JPEG and an old flush cannot release a new decision', async t=>{
  const {s,tick,ctl,reply,sent,output}=await fixture(t);
  let late;
  ctl.frame=new Promise(resolve=>{late=resolve;});
  await tick(1200); await tick(1350,'age');
  ctl.frame=null;await tick(1450,null,41);await tick(1550,null,42);
  late({id:'a/3',sequence:3,epoch:'a',timeMs:1200,jpeg:'old'});
  reply(sent[0],99,{flushed:true});await tick(1600);
  assert.equal(output.at(-1),'age');assert.equal(sent.length,2);
  assert.equal(sent.at(-1).timeMs,1550);
  reply(sent.at(-1),2);await tick(1650);
  assert.equal(output.at(-1),2);
});

for (const cause of ['camera_timeout','observation_gap','worker_timeout']) {
  test('fresh retry after '+cause+' resets the worker once',async t=>{
    const {s,tick,sent,reply,output}=await fixture(t);
    s.pause('delay',cause);
    assert.equal(s.state().recovery?.source,cause);
    await tick(1150,null,41);await tick(1250,null,42);
    assert.equal(sent.at(-1).resetWindow,true);
    reply(sent.at(-1),2);await tick(1300);
    assert.equal(output.at(-1),2);assert.equal(s.phase,'running');
  });
}


import fs from 'node:fs';
import vm from 'node:vm';
const server = fs.readFileSync(new URL('../backend/server.js',import.meta.url),'utf8');
function serverFunction(name,context) {
  const js=server.slice(server.indexOf('function '+name+'('));
  return vm.runInNewContext('('+js.slice(0,js.indexOf('\n}')+2)+')',context);
}
for(const reason of ['timeout','owner','attitude','valid']) {
  test('revalidate after mixer preview at actual bridge boundary: '+reason,async t=>{
    const {s,tick,sent,reply,ctl}=await fixture(t);
    await tick(1350,'age');await tick(1450,null,41);await tick(1550,null,42);
    reply(sent.at(-1),2);
    const downlink=[];
    const send=serverFunction('sendMavlinkCommand',{Buffer,randomUUID:()=> 'id',cinema:s,
      normalizeRoverControl:()=>({leftPwm:1510,rightPwm:1510}),
      experimentLive:{local(){
        if(reason==='timeout')s.clock=()=>2351;
        if(reason==='owner')ctl.owner=false;
        if(reason==='attitude')s.clock=()=>1851;
      }},ROVER_COMMAND_TIMEOUT_MS:500,BRIDGE_COMMAND_PORT:0,BRIDGE_HOST:'stub',
      commandSocket:{send:buf=>downlink.push(JSON.parse(buf.toString()))}});
    s.board.execute=()=>{send('ROVER_DRIVE',{throttle:2,steering:0,reason:'cinematography'});return {safe:true};};
    await tick(1600);
    assert.equal(downlink.length,reason==='valid'?1:0);
    assert.equal(s.phase,reason==='valid'?'running':'fault');
    assert.equal(s.state().last_recovery?.outcome,reason==='valid'?'recovered':undefined);
  });
}
test('one-link outage between ticks cannot be erased by a reconnect',async t=>{
  const {s,tick,sent,reply,output}=await fixture(t);
  await tick(1350,'age');await tick(1450,null,41);await tick(1550,null,42);
  const update=serverFunction('updateConnectionStatus',{cinema:s,systemState:{hardware:{pixhawk:{}}},
    experimentLive:{check(){}},refreshHardwareState(){},io:{emit(){}},addLog(){}});
  update(false); update(true); reply(sent.at(-1),8);await tick(1600);
  assert.equal(s.phase,'fault');assert.equal(output.filter(Number.isInteger).at(-1),1);
});

test('an expired command lease keeps priority over a gimbal interruption',async t=>{
  const {s,tick,output}=await fixture(t);
  await tick(1551,'age');
  assert.equal(s.phase,'fault');assert.equal(s.state().recovery,null);
  assert.match(output.at(-1),/续期超时/);
});

test('late attitude interarrival across supervisor ticks restarts verification',async t=>{
  const {s,tick,ctl,sent,reply}=await fixture(t);
  await tick(1350,'age');await tick(1400,null,41);await tick(1700);
  ctl.seq=42;ctl.at=1701;await tick(1750);
  assert.equal(s.state().recovery.stage,'waiting');
  assert.equal(sent.length,1);
  await tick(1850,null,43);reply(sent.at(-1),2);await tick(1900);
  assert.equal(s.phase,'running');
});

for(const update of [{armed:false},{flightMode:'HOLD'}]){
  test('flight authority change remains terminal even if reversed before next tick '+JSON.stringify(update),async t=>{
    const {s,tick,sent,reply,output}=await fixture(t);
    await tick(1350,'age');await tick(1450,null,41);await tick(1550,null,42);
    const processTelemetry=serverFunction('updateTelemetry',{cinema:s,UWB_USB_ENABLED:true,
      systemState:{telemetry:{armed:true,flightMode:'MANUAL',imuCalibration:{}}},
      refreshHardwareState(){},io:{emit(){}},emitTelemetryUpdate(){},appendTelemetryCsv(){}});
    processTelemetry(update);processTelemetry({armed:true,flightMode:'MANUAL'});
    reply(sent.at(-1),8);await tick(1600);
    assert.equal(s.phase,'fault');assert.equal(output.filter(Number.isInteger).at(-1),1);
  });
}
test('camera timeout from a live request uses a new frame, never the delayed observation',async t=>{
  const {s,tick,sent,reply,output}=await fixture(t);
  const get=s.board.frame;
  s.board.frame=async()=>{throw Object.assign(new Error('timeout'),{name:'TimeoutError'});};
  await tick(1200);s.board.frame=get;
  assert.equal(s.state().recovery.source,'camera_timeout');
  await tick(1300,null,41);await tick(1400,null,42);
  assert.equal(sent.at(-1).resetWindow,true);
  reply(sent.at(-1),2);await tick(1450);
  assert.equal(output.at(-1),2);
});
test('a fault during an established pause cannot schedule an automatic resume',async t=>{
  const {s,tick,output}=await fixture(t);
  await tick(1350,'age');
  for(const time of [1500,1750,2000,2250,2350])await tick(time,'age');
  assert.equal(s.phase,'paused');const id=s.state().pause_id;
  s.pause('second fault','camera_timeout');
  await tick(2500,null,41);await tick(2600,null,42);
  assert.equal(s.phase,'paused');assert.equal(s.state().pause_id,id);
  assert.equal(output.filter(Number.isInteger).at(-1),1);
});

