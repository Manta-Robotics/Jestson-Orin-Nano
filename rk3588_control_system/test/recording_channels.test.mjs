// Pure channel and race tests. No HTTP server, device, URL or encoder.
import test from 'node:test';
import assert from 'node:assert/strict';
import { EventEmitter } from 'node:events';
import { PassThrough } from 'node:stream';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { RecordingControls, RecordingGroup, DualRecording, stereoSources, recordingChannelState } from '../backend/dual_recording.js';
import { SegmentedRecording } from '../backend/segmented_recording.js';

const names = ['gimbal', 'stereo', 'stereo_main', 'stereo_right'];
const settle = () => new Promise(resolve => setImmediate(resolve));
function deferred() {
  let resolve, reject;
  const promise = new Promise((res, rej) => { resolve = res; reject = rej; });
  return { promise, resolve, reject };
}

class Channel {
  constructor(key) {
    this.key = key;
    this.starts = [];
    this.stops = [];
    this.resumed = 0;
    this.phase = 'idle';
  }
  state() {
    return {
      instanceId: this.key, phase: this.phase, desired: !!this.session?.desired,
      active: this.phase === 'recording', error: this.error,
      current: this.session ? { elapsedMs: 427, segmentCount: 1 } : null,
      clip_id: this.key + '-id', clip_no: 1, index_state: 'building'
    };
  }
  start(options) {
    this.starts.push(options);
    this.session = { ...options, desired: !this.error };
    this.phase = this.error ? 'failed' : 'starting';
    return { alreadyRunning: false, state: this.state() };
  }
  async stop(options = {}) {
    if (!this.session?.desired) return;
    this.stops.push(options);
    this.phase = 'stopping';
    if (!options.preserveIntent) this.session.desired = false;
    if (this.closeBarrier) await this.closeBarrier.promise;
    this.phase = options.preserveIntent ? 'suspended' : 'stopped';
    if (this.stopError) throw this.stopError;
  }
  resume() {
    this.resumed++;
    this.phase = 'starting';
  }
}

function fixture() {
  const [gimbal, stereo, stereo_main, stereo_right] = names.map(k => new Channel(k));
  const group = new RecordingGroup(gimbal, { stereo, stereo_main, stereo_right });
  const log = [];
  const hooks = {
    timestamp: () => 'stamp',
    async beforeA8() {
      log.push('before');
      if (hooks.gate) await hooks.gate.promise;
      return { protocol: 'start', streamProfile: 'profile' };
    },
    afterA8() { log.push('start-tf'); },
    tfActive() { log.push('check-tf'); return !!hooks.tf; },
    stopA8() { log.push('stop-camera'); return 'stop'; },
    async finishA8() { log.push('stop-tf'); }
  };
  return { group, log, hooks, c: new RecordingControls(group, hooks), gimbal, stereo, stereo_main, stereo_right };
}

test('unqualified start is A8 alone; unqualified stop closes all and preserves shutdown intent', async () => {
  const {group,gimbal,stereo} = fixture();
  await group.start({name:'legacy'});
  assert.deepEqual(gimbal.starts, [{name:'legacy',independent:true}]);
  for (const source of stereoSources) assert.equal(group.get(source).starts.length,0);
  await group.start({source:'stereo',name:'side'});
  const state = await group.stop({preserveIntent:true});
  assert.equal(state.desired,true);
  assert.equal(state.active,false);
  assert.equal(state.channels.stereo.phase,'idle');
  for (const channel of [gimbal,stereo]) assert.deepEqual(channel.stops,[{preserveIntent:true}]);
  const legacy = new DualRecording(gimbal,stereo);
  assert.equal(legacy.get('stereo'),stereo);
  assert.equal(legacy.state().channels.stereo_main,null);
  await assert.rejects(legacy.start({source:'stereo_right'}));
  assert.deepEqual(gimbal.stops,[{preserveIntent:true}]);
});

for (const source of ['stereo','stereo_main','stereo_right']) {
  test(source+' starts alone, keeps independent intent and never invokes any A8 hook',async () => {
    const {c,group,log}=fixture();
    assert.deepEqual(await c.start(source,{}),{alreadyRunning:false,protocol:null,streamProfile:null});
    assert.deepEqual(group.get(source).starts,[{name:source+'_stamp',independent:true}]);
    for (const other of names.filter(k=>k!==source)) assert.equal(group.get(other).state().desired,false);
    assert.equal(group.state().active,false);
    assert.equal(group.state().desired,true);
    group.get(source).phase='recording';
    const snap=group.state();
    assert.equal(snap.active,true);
    assert.equal(snap.source,source);
    assert.equal(snap.clip_id,null);
    assert.equal(snap.channels[source].index_state,'none');
    assert.equal(snap.channels[source].elapsed_ms,427);
    assert.equal(snap[source].phase,'recording');
    assert.equal((await c.start(source,{name:'ignored'})).alreadyRunning,true);
    assert.equal(group.get(source).starts.length,1);
    assert.deepEqual(await c.stop(source),{protocol:null});
    assert.equal(group.get(source).stops.length,1);
    assert.equal(group.state().desired,false);
    assert.deepEqual(log,[]);
  });
}

test('invalid keys and unconfigured sources never fall back to all or gimbal', async () => {
  const {c,group,gimbal,log}=fixture();
  await group.start();
  delete group.recorders.stereo_right;
  for (const source of ['*','all','constructor','__proto__','stereo_right','',null,1]) {
    await assert.rejects(c.start(source,{}),RangeError);
    await assert.rejects(c.stop(source),RangeError);
    await assert.rejects(group.start({source}));
    await assert.rejects(group.stop({source}));
  }
  assert.equal(gimbal.stops.length,0);
  assert.deepEqual(log,[]);
});

test('a delayed A8 discovery coalesces duplicates without blocking other channels',async () => {
  const {c,hooks,group,gimbal,stereo,log}=fixture();
  hooks.gate=deferred();
  const first=c.start('gimbal',{name:'one'});
  const duplicate=c.start('gimbal',{name:'two'});
  assert.equal(c.pending('gimbal'),true);
  await c.start('stereo',{});
  assert.equal(stereo.state().desired,true);
  assert.equal(gimbal.starts.length,0);
  hooks.gate.resolve();
  assert.deepEqual(await first,{alreadyRunning:false,protocol:'start',streamProfile:'profile'});
  assert.deepEqual(await duplicate,{alreadyRunning:true,protocol:null,streamProfile:null});
  assert.equal(gimbal.starts.length,1);
  assert.equal(gimbal.starts[0].name,'one');
  assert.equal(c.pending('gimbal'),false);
  await c.stop('stereo');
  assert.deepEqual(log,['before','start-tf']);
  assert.equal(group.state().channels.gimbal.desired,true);
  assert.deepEqual(await c.stop('gimbal'),{protocol:'stop'});
  assert.deepEqual(log,['before','start-tf','stop-camera','stop-tf']);
});

test('stop during an A8 start drains pending startup once and rejects restart while closing',async () => {
  const {c,hooks,gimbal,stereo,log}=fixture();
  hooks.gate=deferred();
  gimbal.closeBarrier=deferred();
  const start=c.start('gimbal',{});
  const stop=c.stop('gimbal');
  const duplicate=c.stop('gimbal');
  await assert.rejects(c.start('gimbal',{}));
  assert.equal(gimbal.stops.length,0);
  hooks.gate.resolve();
  await start;
  await settle();
  assert.equal(gimbal.stops.length,1);
  assert.equal(c.pending('gimbal'),true);
  await c.start('stereo',{});
  gimbal.closeBarrier.resolve();
  assert.deepEqual(await stop,await duplicate);
  assert.equal(stereo.state().desired,true);
  assert.equal(c.pending('gimbal'),false);
  assert.deepEqual(log,['before','start-tf','stop-camera','stop-tf']);
});

test('stop-all includes a pending start and another channel already finalizing',async () => {
  const {c,group,hooks,stereo,log}=fixture();
  await c.start('stereo',{});
  stereo.closeBarrier=deferred();
  const close=c.stop('stereo');
  hooks.gate=deferred();
  const start=c.start('gimbal',{});
  const all=c.stop();
  const also=c.stop('stereo_main');
  await settle();
  assert.equal(group.state().channels.stereo.phase,'finalizing');
  for (const name of names) assert.equal(c.pending(name),true);
  await assert.rejects(c.start('stereo_right',{}));
  hooks.gate.resolve(); stereo.closeBarrier.resolve();
  await Promise.all([start,close,all,also]);
  assert.equal(group.state().desired,false);
  assert.equal(stereo.stops.length,1);
  assert.deepEqual(log,['before','start-tf','stop-camera','stop-tf']);
  for (const name of names) assert.equal(c.pending(name),false);
});

test('failed discovery rejects all duplicate requests and permits an explicit retry', async () => {
  const {c,hooks,log,gimbal}=fixture();
  hooks.gate=deferred();
  const both=Promise.allSettled([c.start('gimbal',{}),c.start('gimbal',{})]);
  hooks.gate.reject(new Error('fixture discovery'));
  assert.deepEqual((await both).map(v=>v.status),['rejected','rejected']);
  assert.equal(gimbal.starts.length,0);
  assert.equal(c.pending('gimbal'),false);
  assert.equal(log.includes('start-tf'),false);
  hooks.gate=null;
  await c.start('gimbal',{});
  assert.equal(gimbal.starts.length,1);
});

test('failed stereo startup reports its own error and leaves other channels active',async () => {
  const {c,group,stereo,stereo_main,log}=fixture();
  await c.start('stereo',{});
  stereo.phase='recording';
  stereo_main.error='fixture busy';
  await assert.rejects(c.start('stereo_main',{}),/fixture busy/);
  assert.equal(c.pending('stereo_main'),false);
  const s=group.state();
  assert.equal(s.active,true);
  assert.equal(s.source,'stereo');
  assert.equal(s.channels.stereo.error,null);
  assert.match(s.error,/fixture busy/);
  assert.equal(s.channels.stereo_main.reason.code,'RECORD_FAILED');
  assert.deepEqual(log,[]);
});

test('TF-only stop is honored, and stereo stop does not even query TF',async () => {
  const {c,hooks,log}=fixture();
  hooks.tf=true;
  await c.stop('stereo');
  assert.deepEqual(log,[]);
  await c.stop('gimbal');
  assert.deepEqual(log,['check-tf','stop-camera','stop-tf']);
});

test('source display phase and clip identity survive normalization',()=>{
  for (const [phase,display] of [['stopped','ready'],['recovering','starting'],['suspended','idle'],['stopping','finalizing']]) {
    const raw={phase,clip_id:'a',clip_no:1,index_state:'ready',current:{segmentCount:0}};
    const a8=recordingChannelState(raw,'gimbal');
    assert.equal(a8.phase,display);
    assert.equal(a8.clip_id,'a');
    assert.equal(a8.index_state,'ready');
    assert.equal(!!a8.error,phase==='stopped');
    assert.equal(recordingChannelState(raw,'stereo').clip_id,null);
    assert.equal(raw.clip_id,'a');
  }
});

test('resume keeps independent stereo without A8 and retires a legacy orphan',async () => {
  const {group,gimbal,stereo,stereo_main,stereo_right}=fixture();
  stereo.session={desired:true,independent:true};
  stereo_main.session={desired:true};
  stereo_right.session={desired:false,independent:true};
  group.resume(); await settle();
  assert.equal(stereo.resumed,1);
  assert.equal(stereo_main.resumed,0);
  assert.equal(stereo_main.stops.length,1);
  assert.equal(stereo_right.resumed,0);
  assert.equal(gimbal.resumed,0);
});

test('a legacy group still resumes its desired stereo channels',()=>{
  const {group,gimbal,stereo,stereo_main}=fixture();
  gimbal.session={desired:true}; stereo.session={desired:true};
  group.resume();
  assert.equal(gimbal.resumed,1);
  assert.equal(stereo.resumed,1);
  assert.equal(stereo_main.resumed,0);
});

test('an independent A8 intent cannot revive a legacy stereo orphan',async ()=>{
  const {group,gimbal,stereo}=fixture();
  gimbal.session={desired:true,independent:true}; stereo.session={desired:true};
  group.resume(); await settle();
  assert.equal(gimbal.resumed,1);
  assert.equal(stereo.resumed,0);
  assert.equal(stereo.stops.length,1);
});

test('TF protocol failure cannot prevent stopping local recordings',async ()=>{
  const {c,hooks,group,log}=fixture();
  await c.start('gimbal',{}); await c.start('stereo_right',{});
  hooks.stopA8=()=>{ throw new Error('fixture stop protocol'); };
  await assert.rejects(c.stop(),/fixture stop protocol/);
  assert.equal(group.state().desired,false);
  assert.equal(log.includes('stop-tf'),true);
  for (const k of names) assert.equal(c.pending(k),false);
});

test('a failing stereo finalizer cannot prevent A8 TF shutdown',async ()=>{
  const {c,stereo,gimbal,log}=fixture();
  await c.start('gimbal',{}); await c.start('stereo',{});
  stereo.stopError=new Error('fixture finalizer');
  gimbal.closeBarrier=deferred();
  const stop=assert.rejects(c.stop(),/fixture finalizer/);
  await settle();
  assert.equal(log.includes('stop-tf'),false);
  for (const k of names) assert.equal(c.pending(k),true);
  await assert.rejects(c.start('stereo_right',{}));
  gimbal.closeBarrier.resolve();
  await stop;
  assert.equal(log.includes('stop-tf'),true);
  assert.equal(c.pending('gimbal'),false);
});

test('when camera start has already been sent, local A8 failure unwinds it',async ()=>{
  const {c,gimbal,log}=fixture();
  gimbal.error='fixture full';
  await assert.rejects(c.start('gimbal',{}),/fixture full/);
  assert.deepEqual(log,['before','stop-camera','stop-tf']);
  assert.equal(c.pending('gimbal'),false);
});

test('A8 rollback errors preserve the original failure and still clean up TF',async ()=>{
  const {c,hooks,gimbal,log}=fixture();
  gimbal.error='fixture full';
  hooks.stopA8=()=>{ throw new Error('fixture rollback'); };
  await assert.rejects(c.start('gimbal',{}),err=>{
    assert(err instanceof AggregateError);
    assert.deepEqual(err.errors.map(e=>e.message),['fixture full','fixture rollback']);
    return true;
  });
  assert.deepEqual(log,['before','stop-tf']);
  assert.equal(c.pending('gimbal'),false);
});

test('a durable stereo-only intent really resumes without A8 after a service restart', async t=>{
  const dir=fs.mkdtempSync(path.join(os.tmpdir(),'manta-rec-channels-'));
  const starts=[];
  function rec(source) {
    return new SegmentedRecording({
      directory:path.join(dir,source), input:'fixture',
      reserveBytes:0, reserveRatio:0, diskSpace:()=>({free:1000,total:1000}),
      spawnProcess() {
        starts.push(source);
        const child=new EventEmitter();
        child.stdout=new PassThrough();
        child.stderr=new PassThrough();
        child.kill=signal=>{
          queueMicrotask(()=>child.emit('close',255,signal));
          return true;
        };
        return child;
      }
    });
  }
  function restored() {
    return new RecordingGroup(rec('gimbal'),{stereo_main:rec('stereo_main')});
  }
  const all=[];
  t.after(async()=>{
    for(const g of all) await g.stop();
    fs.rmSync(dir,{recursive:true,force:true});
  });
  const initial=restored();
  all.push(initial);
  await initial.start({source:'stereo_main',name:'session'});
  const id=initial.get('stereo_main').session.id;
  await initial.stop({preserveIntent:true});
  const next=restored();
  all.push(next);
  assert.equal(next.get('stereo_main').session.independent,true);
  assert.equal(next.get('stereo_main').session.id,id);
  next.resume();
  assert.deepEqual(starts,['stereo_main','stereo_main']);
  await next.stop({source:'stereo_main'});
  const stopped=restored();
  all.push(stopped);
  stopped.resume();
  assert.equal(stopped.state().desired,false);
  assert.deepEqual(starts,['stereo_main','stereo_main']);
});

test('a per-channel A8 stop leaves independently started stereo running',async ()=>{
  const {c,gimbal,stereo,log}=fixture();
  await c.start('gimbal',{});
  await c.start('stereo',{});
  stereo.phase='recording';
  const [a,b]=await Promise.all([c.stop('gimbal'),c.stop('gimbal')]);
  assert.deepEqual(a,b);
  assert.equal(gimbal.stops.length,1);
  assert.equal(stereo.stops.length,0);
  assert.equal(stereo.state().active,true);
  assert.deepEqual(log,['before','start-tf','stop-camera','stop-tf']);
});

test('failure in a single stereo stop clears the latch and leaves A8 untouched',async ()=>{
  const {c,stereo,log,gimbal}=fixture();
  await c.start('gimbal',{});
  await c.start('stereo',{});
  stereo.stopError=new Error('fixture stereo close');
  await assert.rejects(c.stop('stereo'),/fixture stereo close/);
  assert.equal(c.pending('stereo'),false);
  assert.equal(gimbal.state().desired,true);
  assert.deepEqual(log,['before','start-tf']);
});

test('a pending stereo start and stop on the same tick cannot leak a running channel',async ()=>{
  const {c,stereo_right,log}=fixture();
  const start=c.start('stereo_right',{});
  const stop=c.stop('stereo_right');
  await Promise.all([start,stop]);
  assert.equal(stereo_right.state().desired,false);
  assert.equal(stereo_right.starts.length,1);
  assert.equal(stereo_right.stops.length,1);
  assert.equal(c.pending('stereo_right'),false);
  assert.deepEqual(log,[]);
});

