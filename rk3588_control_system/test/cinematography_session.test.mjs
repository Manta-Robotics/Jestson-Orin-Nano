import assert from 'node:assert/strict';
import test from 'node:test';
import {CinematographySession,selectedSwimmer} from '../backend/cinematography_session.js';

const sampleBox = {id:'tagged',x:0.1,y:0.2,w:0.2,h:0.3,confidence:0.8};
const another = {...sampleBox, id:'other', x:0.6};
test('only the measured box of the selected swimmer is used', () => {
  const result = {state:'detected',targets:[another,sampleBox],selected_id:'tagged'};
  assert.deepEqual(selectedSwimmer(result), {x1:0.1,y1:0.2,x2:0.1+0.2,y2:0.5,confidence:0.8});
  assert.equal(selectedSwimmer({...result,selected_id:'missing'}),null);
  assert.equal(selectedSwimmer({...result,state:'predicted'}),null);
  assert.equal(selectedSwimmer({...result,selected_id:null}),null);
});

test('mode switches release outputs and ignore the previous camera and actor responses', async t => {
  let now=1000, sequence=0, callback;
  const camera=[], frames=[], commands=[], events=[];
  const board = {clock:()=>now,leaseMs:350,blocker:()=>null, camera:enabled=>camera.push(enabled),
    releaseCamera:()=>camera.push('stop'),neutral:reason=>commands.push(reason),reset(){},
    openPolicy(c) { callback=c; return {send:frame=>frames.push(frame),close(){}}; },
    event:(name,detail)=>events.push({name,detail}),
    frame:async id=>({id:id||'s/'+sequence,sequence,timeMs:now,epoch:'s',jpeg:'sample'}),
    execute(decision,age) {commands.push([decision.mode,age]); return {safe:true,executedMode:'relative_hold'};}};
  const session = new CinematographySession(board);
  t.after(()=>session.stop());
  session.start();
  callback.ready('u57');
  const frame = async (n, visual=true) => {
    sequence=n; now=1000+200*n;
    if (visual) session.vision({detector:'swimmer',frame_id:'s/'+n,state:'detected',targets:[sampleBox],selected_id:'tagged'});
    await session.pollFrame(session.generation);
  };
  const receive=(id,timeMs,decision=null)=>callback.sample({frameId:id,timeMs,decision});
  const decision=(id,time)=>({mode:'world_hold',intentId:0,observationFrameId:id,observationTimeMs:time});
  await frame(1); receive(1,1200,decision(1,1200));
  await frame(2); receive(2,1400);
  await frame(3); receive(3,1600,decision(2,1400));
  session.tick();
  assert.deepEqual(commands.at(-1),['world_hold',200]);
  assert.equal(events.findLast(e=>e.name==='decision').detail.frame_id,'s/2');
  assert.equal(session.state().executed_mode,'RELATIVE_HOLD');
  const retired=callback;
  session.setVision(false);
  assert.deepEqual(camera,[true,'stop',false]);
  retired.error('old tracker exited');
  retired.sample({frameId:3,timeMs:1600,decision:decision(3,1600)});
  assert.equal(session.state().state,'starting');
  callback.ready('u57');
  await frame(4,false);
  assert.equal(frames.at(-1).target,null);
  assert.equal(frames.at(-1).visualEnabled,false);
  receive(4,1800,decision(4,1800));
  assert.equal(session.state().state,'running');
  session.tick();
  now+=1100;
  session.tick();
  assert.equal(session.active,false);
  assert.equal(camera.at(-1),'stop');
  assert.equal(typeof commands.at(-1),'string');
});

test('selecting an unavailable vessel preserves the desired class and stops the previous session', t => {
  const calls = [];
  const session = new CinematographySession({ blocker: () => null, leaseMs: 350,
    visionTargets: () => ({ swimmer: true, swim_cap: false }),
    neutral: reason => calls.push(reason), reset() {},
    camera: (enabled, target) => calls.push([enabled, target]),
    releaseCamera: () => calls.push('release'),
    openPolicy: () => ({ close() {} }), event() {} });
  t.after(() => session.stop());
  session.start();
  session.phase = 'running';
  const generation = session.generation;
  session.setVision(true, 'vessel');
  assert.equal(session.active, false);
  assert.ok(session.generation > generation);
  assert.equal(session.state().vision_target, 'vessel');
  assert.equal(session.state().vision_targets.vessel.available, false);
  assert.equal(session.state().can_start, false);
  assert.ok(calls.includes('cinema_stop'));
  assert.throws(() => session.start(), /模型待配置或下载/);
  assert.deepEqual(calls.filter(Array.isArray), [[true, 'swimmer']]);
});

test('one selected vessel class drives independent requests, waits neutral for readiness and invalidates a replaced target', async t => {
  let clock = 1000, waiting = 'model_loading', callbacks;
  const cameras = [], demands = [], writes = [], frames = [];
  const session = new CinematographySession({ blocker: () => null, clock: () => clock, leaseMs: 350,
    visionTargets: () => ({ swimmer: true, swim_cap: true, vessel: true }),
    prepare: (enabled, target) => demands.push(enabled ? target : null), releasePerception: () => demands.push(null),
    acquiring: () => waiting, camera: (_enabled, target) => cameras.push(target), releaseCamera() {},
    neutral: () => writes.push('neutral'), reset() {}, event() {},
    openPolicy(c) { callbacks = c; return { close() {}, send: frame => frames.push(frame) }; },
    frame: async id => ({ id, epoch: 'camera', sequence: 1, timeMs: clock, jpeg: 'fixture' }),
    execute: () => { writes.push('drive'); return { safe: true }; } });
  t.after(() => session.stop());
  session.setVision(true, 'vessel'); session.start(); callbacks.ready('fixture');
  session.vision({ detector: 'vessel', frame_id: 'camera/f1', state: 'detected', selected_index: 0,
    targets: [{ id: null, x: 0.2, y: 0.2, w: 0.3, h: 0.3, confidence: 0.9 }] });
  session.tick(); await Promise.resolve();
  assert.deepEqual(cameras, ['vessel']); assert.equal(demands.at(-1), 'vessel');
  assert.deepEqual(writes, ['neutral']); assert.equal(frames.length, 0);
  waiting = null; session.tick(); await Promise.resolve();
  assert.equal(frames.length, 1);
  callbacks.sample({ frameId: 1, timeMs: clock, decision: { mode: 'relative_hold', intentId: 0,
    observationFrameId: 1, observationTimeMs: clock } });
  session.tick(); assert.equal(writes.at(-1), 'drive');
  session.setVision(true, 'vessel'); assert.equal(cameras.length, 1);
  const oldCallback = callbacks;
  session.setVision(true, 'swim_cap');
  assert.equal(cameras.at(-1), 'swim_cap'); assert.equal(demands.at(-1), 'swim_cap');
  assert.equal(session.decision, null);
  oldCallback.error('retired vessel'); assert.equal(session.phase, 'starting');
});

test('cinema waits neutral while the previous camera process retires, then retries without duplicate starts', t => {
  let retired = false, attempts = 0, starts = 0, at = 1000;
  const writes = [];
  const session = new CinematographySession({ blocker: () => null, clock: () => at,
    visionTargets: () => ({ swim_cap: true }), leaseMs: 350,
    neutral: () => writes.push('neutral'), reset() {}, event() {}, releaseCamera() {},
    camera() { attempts++; if (!retired) return false; starts++; return true; },
    openPolicy: () => ({ close() {}, send() { throw new Error('unexpected frame'); } }),
    execute() { throw new Error('drive while acquiring'); } });
  t.after(() => session.stop());
  session.setVision(true, 'swim_cap'); session.start();
  assert.equal(session.phase, 'starting'); assert.equal(starts, 0);
  session.tick(); assert.equal(starts, 0); assert.deepEqual(writes, ['neutral']);
  retired = true; session.tick(); session.tick();
  assert.equal(starts, 1); assert.equal(attempts, 3);
  session.stop();
  retired = false; session.start(); at += 45001; session.tick();
  assert.equal(session.phase, 'fault'); assert.equal(starts, 1);
  assert.equal(writes.at(-1), 'neutral');
});

test('scene state keeps at most 60 distinct measured relative positions and reports sample age', () => {
  let tickAt = 1000, sampleAt = Date.now() - 200;
  const board = { clock: () => tickAt, leaseMs: 350, blocker: () => null, reset() {}, event() {},
    execute: () => ({ safe: true, executedMode: 'move', scene: {
      status: 'live', reason: null, source: 'uwb_relative', frame: 'boat_origin_ne',
      sample_at_ms: sampleAt, boat: { north_m: 0, east_m: 0, heading_deg: 20 },
      swimmer: { north_m: sampleAt, east_m: 3 },
      gimbal: { valid: false, yaw_relative_deg: null, pitch_deg: null, sample_at_ms: null }
    } }) };
  const session = new CinematographySession(board);
  session.clearObservation();
  session.phase = 'running';
  session.decision = { intentId: 1, mode: 'move' };
  session.decisionTime = tickAt;
  for (let i = 0; i < 65; i++) { session.tick(); sampleAt += 1; tickAt += 1; }
  session.tick();
  session.tick(); // Reusing the same UWB acquisition must not add a point.
  const scene = session.state().scene;
  assert.equal(scene.status, 'live');
  assert.equal(scene.trail.length, 60);
  assert.equal(scene.trail.at(-1).at_ms, sampleAt);
  assert.ok(scene.age_ms >= 0 && scene.age_ms < 1000);
});


test('reported worker durations cannot refresh a stale observation or mask stop latency', async t => {
  const {s, frames, tick, reply, drive} = controlledSession(t);
  const events = [];
  s.board.event = (type, data) => events.push({type, data});
  s.board.execute = (d,age) => { drive.push([d.intentId,age]); return {safe:true, drive:{gate:'tracking'}}; };
  await tick(1000);
  reply(frames[0], 1, {pipeline:{release:'frame', readMs:999, actorMs:3}});
  await tick(1150);
  await tick(1250);
  await tick(1450);
  await tick(1650);
  await tick(1900);
  s.board.releaseCamera = () => { s.clock = () => 2400; };
  await tick(2010);
  const row = events.find(e=>e.type==='timing').data.pipeline;
  assert.equal(row.at_ms,2010);
  assert.equal(row.observation_age_ms,1010);
  assert.equal(row.pending_ms,760);
  assert.equal(row.pending_frame,'a/2');
  assert.equal(s.phase,'paused');
  assert.match(drive.at(-1),/策略或画面超时/);
  reply(frames[1], 2, {pipeline:{readyMs:2400}});
  assert.equal(s.decision,null);
});

test('early worker release preserves the next request and the original observation clock', async t => {
  const {s,frames,tick,reply,drive} = controlledSession(t);
  const records = [];
  s.board.event = (k,d) => { if(k==='decision') records.push(d.pipeline); };
  await tick(1000); reply(frames[0],1);
  await tick(1200); reply(frames[1],null,{nextDecisionMs:1500});
  await tick(1400); reply(frames[2],null,{nextDecisionMs:1500,
    pipeline:{readMs:1403,prepareMs:14,readyMs:1420}});
  await tick(1600);
  reply(frames[2],2,{flushed:true,pipeline:{release:'next_frame',actorMs:40,readyMs:1598}});
  assert.equal(s.pending.sequence,frames[3].frameId);
  assert.equal(records.at(-1).observation_age_ms,200);
  assert.equal(records.at(-1).worker_read_delay_ms,3);
  assert.equal(records.at(-1).prepare_ms,14);
  assert.equal(records.at(-1).actor_ms,40);
  assert.equal(records.at(-1).result_delivery_ms,2);
  assert.equal(records.at(-1).release,'next_frame');
  await tick(1650);
  assert.deepEqual(drive.at(-1),[2,250]);
});

function controlledSession(t) {
  let now = 1000, seq = 0, stale = null, callbacks, nextFrame;
  const frames = [], drive = [], pauses = [];
  const s = new CinematographySession({
    clock: () => now, leaseMs: 350, defaultVisionEnabled: false, blocker: () => null,
    acquiring: () => stale, camera: () => true, releaseCamera() {}, reset() {}, event() {},
    neutral: reason => drive.push(reason), pauseDrive: () => pauses.push(now),
    frame: async () => nextFrame ?? { id: 'a/' + ++seq, epoch: 'a', sequence: seq, timeMs: now, jpeg: 'image' },
    openPolicy(cb) { callbacks = cb; return { send: f => frames.push(f), close() {} }; },
    execute(d, age) { drive.push([d.intentId, age]); return { safe: true }; }
  });
  s.start(); callbacks.ready('test'); t.after(() => s.stop());
  const tick = async (at, missing = null, frame = null) => {
    now = at; stale = missing; nextFrame = frame; s.tick(); await Promise.resolve();
  };
  const reply = (f, id, extra = {}) => callbacks.sample({ frameId: f.frameId, timeMs: f.timeMs,
    decision: id == null ? null : { mode: 'move', intentId: id, observationFrameId: f.frameId,
      observationTimeMs: f.timeMs }, ...extra });
  return { s, frames, drive, pauses, tick, reply };
}

for (const missing of ['uwb_stale', 'stereo_unavailable']) {
  test('cinema discards buffered images and policy responses on recovery from ' + missing, async t => {
    const { s, frames, drive, pauses, tick, reply } = controlledSession(t);
    await tick(1000); reply(frames[0], 4); await tick(1050);
    await tick(1200); const retired = frames.at(-1);
    await tick(1250, missing); await tick(2200, missing);
    assert.deepEqual(pauses, [1250]); assert.equal(drive.at(-1), missing);
    await tick(2250, null, { id: 'a/3', epoch: 'a', sequence: 3, timeMs: 2249, jpeg: 'cached' });
    assert.equal(frames.length, 2);
    await tick(2450); const fresh = frames.at(-1);
    assert.equal(fresh.resetWindow, true); assert.equal(fresh.timeMs, 2450);
    reply(retired, 5); await tick(2500);
    assert.equal(s.phase, 'starting'); assert.equal(drive.at(-1), missing);
    reply(fresh, 6); await tick(2550);
    assert.deepEqual(drive.at(-1), [6, 100]);
    await tick(2650); assert.equal(frames.at(-1).resetWindow, undefined);
    await tick(2700, missing); await tick(3000);
    assert.equal(frames.at(-1).resetWindow, true);
    assert.equal(drive.at(-1), missing);
  });
}

test('slot is released without a future frame and deadlines use the original capture clock', async t => {
  const { s, frames, tick, reply, drive } = controlledSession(t);
  await tick(1000); reply(frames[0], 0); await tick(1050);
  await tick(1200); reply(frames.at(-1), null, { nextDecisionMs: 1500 });
  await tick(1400); const f = frames.at(-1);
  reply(f, null, { nextDecisionMs: 1500 });
  await tick(1499); assert.equal(frames.length, 3);
  await tick(1500);
  assert.equal(frames.length, 3);
  reply(f, 99); assert.equal(s.decision.intentId, 0);
  reply(f, 1, { flushed: true }); await tick(1550);
  assert.deepEqual(drive.at(-1), [1, 150]);
  await tick(1600); assert.equal(frames.at(-1).type, 'frame');
  for (const at of [1850, 2100, 2350, 2401]) await tick(at);
  assert.equal(s.phase, 'paused'); assert.match(drive.at(-1), /策略或画面超时/);
});

test('a JPEG read in flight at loss cannot clear the post-recovery request', async t => {
  const { s, frames, tick, reply } = controlledSession(t);
  let resolve;
  const old = new Promise(done => { resolve = done; });
  await tick(1000, null, old); await tick(1050, 'uwb_stale');
  await tick(2050); assert.equal(frames.length, 1);
  resolve({ id:'a/10', epoch:'a', sequence:10, timeMs:1000, jpeg:'discard' });
  await new Promise(done => setImmediate(done));
  assert.equal(frames.length, 1); assert.equal(s.pending.sequence, frames[0].frameId);
  reply(frames[0], 1); assert.equal(s.phase, 'running');
});

test('delayed decision reply never blocks, clears or replaces the subsequent camera request', async t => {
  const { s, frames, tick, reply, drive } = controlledSession(t);
  await tick(1000); reply(frames[0], 1);
  await tick(1200); reply(frames[1], null, { nextDecisionMs: 1500 });
  await tick(1400); reply(frames[2], null, { nextDecisionMs: 1500 });
  await tick(1600);
  assert.equal(frames[3].timeMs, 1600);
  reply(frames[2], 2, { flushed: true });
  assert.equal(s.pending.sequence, frames[3].frameId);
  reply(frames[3], null, { nextDecisionMs: 2000 });
  await tick(1650); assert.deepEqual(drive.at(-1), [2, 250]);
  await tick(1800); reply(frames.at(-1), null, { nextDecisionMs: 2000 });
  await tick(2000); const late = frames.at(-2);
  await tick(2050, 'uwb_stale'); reply(late, 3, { flushed: true });
  assert.equal(s.decision, null); assert.equal(drive.at(-1), 'uwb_stale');
});

test('timing digest distinguishes held samples and a missed command lease never renews', async t => {
  const { s, frames, tick, reply, drive } = controlledSession(t);
  const records = [];
  s.board.event = (k,d) => { if (k === 'timing') records.push(d.reason); };
  s.board.execute = () => ({ safe:true, throttlePercent:3, measurementAt:900, drive:{gate:'tracking'} });
  await tick(1000); reply(frames[0], 4);
  await tick(1050); await tick(1100); await tick(1451);
  assert.equal(s.phase, 'fault');
  assert.match(drive.at(-1), /船体控制指令续期超时/);
  assert.equal(records.length, 1);
  assert.match(records[0], /ticks=2 positions=1 decisions=1/);
  assert.match(records[0], /peakThrottle=3.0 move\/tracking=2/);
});

test('cold startup requires an explicit click and healthy preflight, never a hull output', async t => {
  let now=0, blocker=null, cb, starts=0;
  const pending=[], neutral=[];
  const s = new CinematographySession({
    defaultVisionEnabled:false, clock:()=>now, blocker:()=>blocker, isAttitudeGap:b=>b==='age',
    leaseMs:500, reset(){}, neutral:r=>neutral.push(r), event(){}, camera:()=>true, releaseCamera(){},
    frame:async()=>({id:'a/'+now,sequence:now,timeMs:now,epoch:'a',jpeg:'sample'}),
    openPolicy(c) {starts++; cb=c; return {send:q=>pending.push(q),close(){}};},
    execute:()=>assert.fail('no accepted decision')
  });
  t.after(()=>s.stop());
  s.state(); s.tick(); assert.equal(starts,0); assert.equal(s.canLeadWithBeacon,false);
  s.start(); assert.equal(starts,1); assert.equal(s.canLeadWithBeacon,true);
  now=450; blocker='age'; s.tick(); assert.equal(s.canLeadWithBeacon,false);
  assert.equal(s.phase,'starting'); assert.equal(neutral.at(-1),'age');
  now=12000; cb.ready('u57'); s.tick(); assert.equal(pending.length,0);
  blocker=null; s.tick(); await Promise.resolve();
  assert.equal(pending[0].resetWindow,true); assert.equal(pending[0].timeMs,12000);
  assert.equal(s.canLeadWithBeacon,true); assert.equal(starts,1);
  blocker='pixhawk_offline'; s.tick(); assert.equal(s.phase,'fault');
});

test('gap has a one-use operator resume, retry must use a new image and decision', async t => {
  const {s,frames,reply,drive,tick}=controlledSession(t);
  const original=s.policy;
  await tick(1000); reply(frames[0],1); await tick(1050); await tick(1200);
  reply(frames[1],null,{type:'observation_gap',reason:'Camera clock discontinuity'});
  const id=s.state().pause_id;
  assert.ok(id); assert.equal(s.state().can_set_p,false);
  assert.equal(s.canLeadWithBeacon,false); assert.equal(s.execution,null);
  assert.equal(s.active,true); assert.equal(s.state().can_stop,true);
  await tick(1300,'uwb_stale'); assert.equal(s.state().can_resume,false);
  assert.throws(()=>s.resume(id),/uwb_stale/);
  assert.throws(()=>s.setVision(true));
  await tick(5000); assert.equal(s.phase,'paused'); assert.equal(frames.length,2);
  assert.throws(()=>s.resume('stale'));
  s.resume(id); assert.equal(s.policy,original); assert.throws(()=>s.resume(id));
  await tick(5050,null,{id:'a/3',sequence:3,timeMs:4999,epoch:'a',jpeg:'cache'});
  assert.equal(frames.length,2);
  reply(frames[1],2); assert.equal(s.decision,null);
  await tick(5250); assert.equal(frames[2].resetWindow,true);
  assert.equal(drive.filter(Array.isArray).length,2);
  reply(frames[2],3); await tick(5300);
  assert.deepEqual(drive.at(-1),[3,50]);
  s.board.isAttitudeGap = b => b==='age';
  s.board.blocker = ()=>'age'; await tick(5350); assert.equal(s.phase,'paused');
  s.board.blocker = ()=>null; await tick(5400); assert.equal(s.phase,'paused');
  assert.throws(()=>s.resume(id));
  s.board.blocker = ()=>'disarm'; await tick(5450); assert.equal(s.phase,'fault');
});

test('a late camera callback cannot classify a missed hull lease as a recoverable gap',async t=>{
  const {s,tick,frames,reply,drive}=controlledSession(t);
  await tick(1000); reply(frames[0],1); await tick(1050);
  const events=[]; s.board.event=(k,d)=>events.push([k,d]);
  s.clock=()=>4200;
  s.pause('相机取帧超时','camera_timeout');
  assert.equal(s.phase,'fault'); assert.match(drive.at(-1),/续期超时/);
  const end=events.at(-1)[1]; assert.equal(end.source,'drive_lease'); assert.equal(end.drive_gap_ms,3150);
  assert.equal(s.state().can_resume,false);
});

test('camera timeout during fresh control pauses; invalid header and epoch remain fatal',async t=>{
  const {s,tick,frames,reply}=controlledSession(t);
  await tick(1000); reply(frames[0],1); await tick(1050);
  s.board.frame=async()=>{throw Object.assign(new Error('timeout'),{name:'TimeoutError'});};
  await tick(1200); assert.equal(s.phase,'paused'); assert.equal(s.execution,null);
  s.resume(s.state().pause_id);
  s.board.frame=async()=>({id:'b/2',epoch:'b',sequence:2,timeMs:1250,jpeg:'image'});
  await tick(1250); assert.equal(s.phase,'fault'); assert.match(s.lastReason,/重新连接/);
});

test('sampling slots do not inherit cumulative tick delays or replay missed slots',async t=>{
  const {s,tick,frames,reply}=controlledSession(t);
  for (const at of [1000,1220,1440,1605,1801,2210]) {
    await tick(at); reply(frames.at(-1),null);
  }
  assert.deepEqual(frames.map(q=>q.timeMs),[1000,1220,1440,1605,1801,2210]);
  await tick(2260); assert.equal(frames.length,6); assert.equal(s.nextFrameAt,2400);
});

