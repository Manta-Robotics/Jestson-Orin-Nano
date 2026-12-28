import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { EventEmitter } from 'node:events';
import { PassThrough } from 'node:stream';
import { SegmentedRecording } from '../backend/segmented_recording.js';

function makeRecorder(t, beforeSpawn = () => {}) {
  const directory = fs.mkdtempSync(path.join(os.tmpdir(), 'manta-persistence-'));
  const events = [];
  const options = {
    directory, input: 'mock', diskSpace: () => ({ free: 10 ** 10, total: 10 ** 11 }),
    onChange: state => events.push(state.phase),
    spawnProcess(binary, args) {
      const child = new EventEmitter();
      child.stdout = new PassThrough();
      child.stderr = new PassThrough();
      child.output = args.at(-1).replace('%06d', '000001');
      child.kill = signal => {
        events.push([signal, read().desired]);
        queueMicrotask(() => child.emit('close', 255, signal));
        return true;
      };
      beforeSpawn(recorder);
      return child;
    }
  };
  const recorder = new SegmentedRecording(options);
  const read = () => JSON.parse(fs.readFileSync(recorder.activeFile));
  t.after(async () => {
    await recorder.stop();
    fs.rmSync(directory, { recursive: true, force: true });
  });
  return { recorder, events, read, options };
}

function watch(t) {
  const writes = [];
  const sync = fs.fsyncSync;
  t.mock.method(fs, 'fsyncSync', fd => {
    sync(fd);
    writes.push('sync');
  });
  const rename = fs.renameSync;
  t.mock.method(fs, 'renameSync', (tmp, dest) => {
    rename(tmp, dest);
    writes.push(path.basename(dest));
  });
  return writes;
}

test('four-channel start preserves two durable files per channel with one notification', async t => {
  const writes = watch(t);
  const channels = Array.from({ length: 4 }, () => makeRecorder(t));
  for (const { recorder, events, read } of channels) {
    const result = recorder.start();
    assert.equal(result.state.phase, 'starting');
    assert.equal(result.state.active, false);
    assert.equal(read().desired, true);
    assert.deepEqual(read(), recorder.session);
    assert.deepEqual(events, ['starting']);
    assert.equal(recorder.start().alreadyRunning, true);
  }
  assert.deepEqual(writes, channels.flatMap(({ recorder }) =>
    ['sync', recorder.session.id + '.json', 'sync', 'active.json']));
  for (const { recorder, events, read } of channels) {
    await recorder.stop();
    assert.equal(read().desired, false);
    assert.deepEqual(events.slice(1), ['stopping', ['SIGINT', false], 'stopped']);
  }
});

test('first frame and a restarted recording cannot reuse the initial snapshot', async t => {
  const writes = watch(t);
  const { recorder, read, options } = makeRecorder(t);
  recorder.start();
  const child = recorder.run.child;
  const moof = Buffer.alloc(32);
  moof.writeUInt32BE(32);
  moof.write('moof', 4);
  fs.writeFileSync(child.output, moof);
  writes.length = 0;
  child.stdout.write('frame=1\n');
  assert.equal(read().segments[0].size, moof.length);
  assert.equal(writes.length, 4);
  await recorder.stop({ preserveIntent: true });
  assert.equal(read().desired, true);
  const next = new SegmentedRecording(options);
  writes.length = 0;
  next.resume();
  assert.equal(writes.length, 4);
  await next.stop();
  assert.equal(read().desired, false);
});

for (const what of ['missing', 'corrupt', 'changed']) {
  test('launch re-persists after ' + what + ' startup data', async t => {
    const writes = watch(t);
    const { recorder, read } = makeRecorder(t, r => {
      if (what === 'missing') fs.unlinkSync(r.activeFile);
      if (what === 'corrupt') {
        const p = path.join(r.metadataDirectory, r.session.id + '.json');
        fs.writeFileSync(p, Buffer.alloc(fs.statSync(p).size, 32));
      }
      if (what === 'changed') r.session.title = 'updated';
    });
    recorder.start();
    assert.equal(writes.length, 8);
    assert.deepEqual(read(), recorder.session);
    assert.deepEqual(JSON.parse(fs.readFileSync(path.join(recorder.metadataDirectory, recorder.session.id + '.json'))), read());
  });
}

test('failed initial active sync does not spawn a child or mark intent committed', t => {
  let spawned = false;
  const { recorder, options } = makeRecorder(t, () => { spawned = true; });
  const sync = fs.fsyncSync;
  let count = 0;
  t.mock.method(fs, 'fsyncSync', fd => {
    if (++count === 2) throw new Error('write failed');
    sync(fd);
  });
  assert.throws(() => recorder.start(), /write failed/);
  assert.equal(spawned, false);
  assert.equal(recorder.state().desired, false);
  assert.equal(new SegmentedRecording(options).state().desired, false);
});
