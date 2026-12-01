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
