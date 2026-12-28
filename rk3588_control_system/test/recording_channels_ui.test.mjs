import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';

const sources = ['gimbal', 'stereo', 'stereo_main', 'stereo_right'];
const read = path => fs.readFileSync(new URL('../frontend/' + path, import.meta.url), 'utf8');
const snapshot = (revision, override = {}) => ({
  revision, instanceId: 'one',
  channels: Object.fromEntries(sources.map(s => [s, override[s] || { phase: 'idle', desired: false }]))
});
const recording = { phase: 'recording', desired: true, active: true, elapsed_ms: 62000 };

function ui(send) {
  const buttons = sources.map((source, i) => ({
    dataset: { recordSource: source, index: '0' + i }, span: {}, small: {},
    setAttribute(name, value) { this[name] = value; },
    querySelector(selector) { return this[selector]; },
    addEventListener(_, fn) { this.click = fn; }
  }));
  const sandbox = { window: {}, document: { querySelectorAll: () => buttons }, setTimeout() {}, clearTimeout() {} };
  vm.runInNewContext(read('js/recording-channels.js'), sandbox);
  const calls = [], errors = [];
  let owner = true;
  const controls = sandbox.window.MantaRecordingChannels.create({
    localize: (_, en) => en, available: () => owner,
    send(action, body) { calls.push([action, body.source]); return send?.(); },
    notify: message => errors.push(message)
  });
  return { controls, buttons, calls, errors, owner(value) { owner = value; controls.render(); } };
}

test('all three views show the same four independent sources, with no legacy start on the gimbal page', () => {
  for (const page of ['mobile-preview-kimi-k26.html', 'mobile-preview.html', 'gimbal.html']) {
    const html = read(page);
    assert.deepEqual(Array.from(html.matchAll(/data-record-source="([^"]+)"/g), m => m[1]), sources);
    assert.match(html, /js\/recording-channels\.js/);
    assert.match(html, /css\/recording-channels\.css/);
  }
  assert.doesNotMatch(read('js/page_gimbal.js'), /recording\/start|recording\/stop/);
});

test('A8, stereo, TF and finalization do not change the other buttons', async () => {
  const { controls, buttons, calls } = ui();
  const status = snapshot(1, { stereo: recording, stereo_main: { phase: 'finalizing' } });
  controls.accept({ ...status, active: true });
  assert.equal(buttons[0].small.textContent, 'Record');
  assert.equal(buttons[1].small.textContent, '01:02');
  assert.equal(buttons[2].disabled, true);
  assert.equal(buttons[3].disabled, false);
  buttons.forEach(b => b.click());
  assert.deepEqual(calls, [['recordStart', 'gimbal'], ['recordStop', 'stereo'], ['recordStart', 'stereo_right']]);
  await Promise.resolve();
  controls.accept({ ...snapshot(2), camera: { enabled: true, recording: true } });
  assert.equal(buttons[0].small.textContent, 'Stop TF');
  buttons[0].click();
  assert.deepEqual(calls.at(-1), ['recordStop', 'gimbal']);
});

test('ownership, disconnect and new server revisions never produce a command', () => {
  const { controls, buttons, calls, owner } = ui();
  controls.accept(snapshot(2, { stereo_main: recording }));
  owner(false);
  buttons.forEach(b => b.click());
  owner(true);
  assert.equal(controls.accept(snapshot(1)), false);
  controls.disconnect();
  buttons.forEach(b => b.click());
  assert.ok(buttons.every(b => b.disabled));
  controls.accept({ ...snapshot(0, { stereo_main: recording }), instanceId: 'two' });
  assert.equal(controls.accept(snapshot(90)), false);
  assert.equal(buttons[2].small.textContent, '01:02');
  assert.deepEqual(calls, []);
  buttons[2].click();
  assert.deepEqual(calls, [['recordStop', 'stereo_main']]);
});

test('legacy snapshots never start all cameras and label the aggregate stop explicitly', () => {
  const { controls, buttons, calls } = ui();
  controls.accept({ active: false, phase: 'idle' });
  buttons.forEach(b => b.click());
  assert.deepEqual(calls, []);
  controls.accept({ desired: true, phase: 'recovering' });
  assert.equal(buttons[0].small.textContent, 'Stop all');
  buttons.forEach(b => b.click());
  assert.deepEqual(calls, [['recordStop', undefined]]);
});

test('late command failures preserve the latest authoritative state and prevent duplicate clicks', async () => {
  const { controls, buttons, calls, errors } = ui(() => Promise.reject(new Error('unreachable')));
  controls.accept(snapshot(1, { stereo_right: recording }));
  const response = controls.set('stereo_right', false);
  buttons[3].click();
  assert.equal(calls.length, 1);
  await response;
  assert.deepEqual(errors, ['unreachable']);
  assert.equal(buttons[3].small.textContent, '01:02');
});

test('mock and live transport preserve source IDs, owner header, and independent states', async () => {
  const posts = [];
  const sandbox = { window: {}, console, setInterval() {}, clearInterval() {},
    fetch: async (url, req) => {
      posts.push([url, JSON.parse(req.body), req.headers['X-Manta-Client']]);
      return { ok: true, json: async () => ({ success: true, state: snapshot(1) }) };
    }
  };
  vm.runInNewContext(read('js/manta-app-transport.js'), sandbox);
  const mock = sandbox.window.MantaAppTransport.create('mock');
  await mock.connect();
  for (const source of sources) await mock.gimbal('recordStart', { source });
  const stopped = await mock.gimbal('recordStop', { source: 'stereo_main' });
  assert.deepEqual(sources.map(s => stopped.state.channels[s].active), [true, true, false, true]);
  const live = sandbox.window.MantaAppTransport.create('live');
  live.connected = true;
  await assert.rejects(live.gimbal('recordStart', { source: 'stereo' }));
  live.canControl = true;
  await assert.rejects(live.gimbal('recordStart'));
  await assert.rejects(live.gimbal('recordStart', { source: 'unknown' }));
  live.emit('recordingState', { active: false });
  await assert.rejects(live.gimbal('recordStart', { source: 'stereo' }));
  live.emit('recordingState', snapshot(0));
  await live.gimbal('recordStart', { source: 'stereo' });
  await live.gimbal('recordStop', { source: 'stereo' });
  assert.deepEqual(posts.map(p => p.slice(0,2)), [
    ['/api/gimbal/recording/start', { source: 'stereo' }],
    ['/api/gimbal/recording/stop', { source: 'stereo' }]
  ]);
  assert.ok(posts[0][2] && posts[0][2] === posts[1][2]);
});
