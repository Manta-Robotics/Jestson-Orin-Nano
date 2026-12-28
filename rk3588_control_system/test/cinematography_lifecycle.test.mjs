import test from 'node:test';
import assert from 'node:assert/strict';
import { mkdtempSync, mkdirSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { installCinematographyApi } from '../backend/cinematography_api.js';
import { CinematographySession } from '../backend/cinematography_session.js';
import { openCinemaPolicy } from '../backend/cinematography_worker.js';

function fixture(t) {
  const workers = [], stops = [], neutral = [];
  let now = 1000;
  const s = new CinematographySession({
    clock: () => now, defaultVisionEnabled: false,
    blocker: () => null, camera() {}, releaseCamera() {}, reset() {},
    openPolicy(cb) {
      let finish;
      const closed = new Promise(resolve => { finish = resolve; });
      const policy = { cb, closed, finish, close() { this.retired = true; } };
      workers.push(policy);
      return policy;
    },
    event: (k, d) => { if (k === 'stop') stops.push(d); },
    neutral: reason => neutral.push(reason),
    execute: () => assert.fail('Unexpected drive')
  });
  t.after(() => s.stop());
  s.start();
  return {s, workers, stops, neutral, advance: ms => {now += ms;}};
}

test('new actor waits for actual exit on vision change and ignores previous callbacks', async t => {
  const { s, workers, stops } = fixture(t);
  s.phase = 'running';
  s.setVision(true);
  s.tick();
  assert.equal(workers[0].retired, true);
  assert.equal(stops[0].source, 'vision_change');
  assert.equal(stops[0].fault, false);
  assert.equal(workers.length, 1);
  workers[0].cb.error('stale');
  workers[0].finish();
  await Promise.resolve();
  s.tick(); s.tick();
  assert.equal(workers.length, 2);
  assert.equal(s.phase, 'starting');
  assert.equal(s.ready, false);
});

test('HTTP stop is idle, records provenance and cancels deferred load', async t => {
  const { s, workers, stops, neutral } = fixture(t);
  const routes = new Map();
  installCinematographyApi({ get() {}, post: (path, cb) => routes.set(path, cb) }, s);
  const stop = () => routes.get('/api/cinematography/stop')({}, {json({ data }) {
    assert.equal(data.state, 'idle');
    assert.equal(data.reason, null);
  }});
  await stop();
  s.start();
  await stop();
  workers[0].finish();
  await Promise.resolve();
  s.tick();
  assert.equal(workers.length, 1);
  assert.equal(neutral.at(-1), 'cinema_stop');
  assert.deepEqual(stops.map(x => [x.reason, x.source, x.fault]),
    Array(2).fill(['api_stop', 'api_stop', false]));
});

test('hung previous actor preserves readiness timeout and cannot restart later', async t => {
  const { s, workers, stops, advance } = fixture(t);
  s.stop();
  s.start();
  advance(45001);
  s.tick();
  workers[0].finish();
  await Promise.resolve();
  s.tick();
  assert.equal(workers.length, 1);
  assert.equal(stops.at(-1).source, 'startup_timeout');
  assert.equal(s.phase, 'fault');
});

test('one worker error retains the first phase and memory evidence and runs no retry', t => {
  const { s, workers, stops, neutral } = fixture(t);
  const runtime = {stage:'warm_batch_3', memory_kib:{failure:{reserved:99}}};
  workers[0].cb.error('OOM', runtime);
  workers[0].cb.error('late process exit');
  s.tick();
  assert.deepEqual(stops, [{reason:'OOM', source:'policy', fault:true, from_phase:'starting', runtime}]);
  assert.equal(s.phase, 'fault');
  assert.equal(neutral.at(-1), 'OOM');
  assert.equal(workers.length, 1);
});

test('worker forwards diagnostics and signals actual close using a stub process', {timeout: 4000}, async t => {
  const root = mkdtempSync(join(tmpdir(), 'manta-cinema-stub-'));
  const prior = process.env.MANTA_PPO_PYTHON;
  t.after(() => {
    if (prior === undefined) delete process.env.MANTA_PPO_PYTHON;
    else process.env.MANTA_PPO_PYTHON = prior;
    rmSync(root, {recursive:true, force:true});
  });
  process.env.MANTA_PPO_PYTHON = 'python3';
  mkdirSync(join(root, 'scripts'));
  writeFileSync(join(root,'scripts','cinematography_policy.py'),
    'print(\'{"type":"ready","policyVersion":"stub","runtime":{"stage":"ready"}}\')\n' +
    'print(\'{"type":"error","reason":"fixture","runtime":{"stage":"frame"}}\')\n');
  const messages = [];
  const worker = openCinemaPolicy(root, {
    ready: (version, info) => messages.push([version, info?.stage]),
    error: (message, info) => {messages.push([message, info?.stage]); worker.close();}
  });
  t.after(() => worker.close());
  await worker.closed;
  assert.deepEqual(messages, [['stub','ready'], ['fixture','frame']]);
});
