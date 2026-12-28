import assert from 'node:assert/strict';
import test from 'node:test';
import fs from 'node:fs';
import vm from 'node:vm';

const source = fs.readFileSync(new URL('../frontend/js/manta-app-transport.js', import.meta.url), 'utf8');
const tick = () => new Promise(resolve => setImmediate(resolve));
function transport(fetch, overrides = {}) {
  const scope = { window: {}, console, Date, performance, AbortController, fetch,
    setTimeout, clearTimeout, setInterval, clearInterval, ...overrides };
  vm.runInNewContext(source, scope);
  return scope.window.MantaAppTransport.create('live');
}
const response = (body, status = 200) => ({ ok: status < 400, status, json: async () => body });

function timerFixture() {
  let now = 0;
  const timers = new Map();
  return {
    globals: {
      performance: { now: () => now },
      setTimeout(fn, ms) {
        const timer = Symbol();
        timers.set(timer, { fn, at: now + ms });
        return timer;
      },
      clearTimeout: timer => timers.delete(timer)
    },
    async advance(ms) {
      now += ms;
      for (const [timer, task] of timers) {
        if (task.at <= now) {
          timers.delete(timer);
          task.fn();
        }
      }
      await tick();
    }
  };
}

test('live pairing submits the PIN to the server and propagates invalid-code responses', async () => {
  const calls = [], live = transport(async (url, options) => {
    calls.push({ url, options }); return response({ success: false, message: 'Incorrect pairing code' }, 401);
  });
  await assert.rejects(live.pair('123'), /六位/); assert.equal(calls.length, 0);
  await assert.rejects(live.pair('123456'), /Incorrect pairing code/);
  assert.equal(calls[0].url, '/api/auth/pair');
  assert.equal(JSON.parse(calls[0].options.body).pin, '123456');
  assert.equal(calls[0].options.credentials, 'same-origin');
  assert.match(calls[0].options.headers['X-Manta-Client'], /^[a-zA-Z0-9_-]{16,80}$/);
});

test('cancelled initial status response cannot resurrect a connection or request control', async () => {
  let finish, sockets = 0, claims = 0;
  const live = transport(() => new Promise(resolve => { finish = resolve; }));
  live.connectSocket = () => { sockets++; }; live.claimControl = () => { claims++; };
  const pending = live.connect(); const rejected = assert.rejects(pending, /连接已取消/);
  await tick(); await live.disconnect();
  finish(response({ success: true, data: {} })); await rejected;
  assert.equal(live.connected, false); assert.equal(sockets, 0); assert.equal(claims, 0);
});

test('connection completes while gimbal open is pending; another owner produces read-only state', async () => {
  for (const readonly of [false, true]) {
    const live = transport(async url => url === '/api/status' ? response({ success: true, data: {} })
      : readonly ? response({ success: false, message: 'Another page already owns control' }, 409)
        : response({ success: true, controlSession: { revision: 1, canControl: true } }));
    live.connectSocket = () => { live.socket = { connected: true, emit() {}, disconnect() {} }; };
    live.controlRevision = 99; // Reusing a transport after backend restart must accept new ownership revisions.
    live.startPolling = live.startDriveKeepalive = () => {};
    let opens = 0; live.openGimbalLink = () => { opens++; return new Promise(() => {}); };
    await live.connect();
    assert.equal(live.connected, true); assert.equal(live.canControl, !readonly); assert.equal(opens, readonly ? 0 : 1);
    await live.disconnect();
  }
});

test('a delayed control-claim response cannot restore authority after disconnect', async () => {
  let finish;
  const live = transport(async url => url === '/api/status' ? response({ success: true, data: {} })
    : new Promise(resolve => { finish = resolve; }));
  live.connectSocket = () => { live.socket = { connected: true, emit() {}, disconnect() {} }; };
  const pending = live.connect(), rejected = assert.rejects(pending, /连接已取消/);
  await tick(); await live.disconnect();
  finish(response({ success: true, controlSession: { revision: 2, canControl: true } }));
  await rejected;
  assert.equal(live.connected, false); assert.equal(live.canControl, false);
});

test('connection succeeds when individual phases are healthy but exceed the old shared deadline', async () => {
  const clock = timerFixture();
  let finishStatus, finishSocket, finishClaim;
  const live = transport(url => new Promise(resolve => {
    if (url === '/api/status') finishStatus = resolve;
    else if (url === '/api/control/claim') finishClaim = resolve;
  }), clock.globals);
  live.connectSocket = () => { live.socket = { disconnect() {} }; };
  live.waitForSocket = () => new Promise(resolve => { finishSocket = resolve; });
  live.startPolling = live.startDriveKeepalive = () => {};
  live.openGimbalLink = async () => {};
  const connected = live.connect();
  connected.catch(() => {});
  await tick();
  await clock.advance(4500);
  finishStatus(response({ success: true, data: {} }));
  await tick();
  await clock.advance(4000);
  finishSocket();
  await tick();
  await clock.advance(600);
  finishClaim(response({ success: true, controlSession: { revision: 1, canControl: true } }));
  await connected;
  assert.equal(live.connected, true);
  assert.equal(live.canControl, true);
});

test('a stalled status reports its own timeout and never opens a socket', async () => {
  const clock = timerFixture();
  let signal;
  const live = transport((_url, options) => {
    signal = options.signal;
    return new Promise(() => {});
  }, clock.globals);
  let opened = 0;
  live.connectSocket = () => { opened++; };
  const rejected = assert.rejects(live.connect(), /读取船端状态超时/);
  await tick();
  await clock.advance(7000);
  await rejected;
  assert.equal(signal.aborted, true);
  assert.equal(opened, 0);
  assert.equal(live.connected, false);
});

test('pairing handles an invalid session response and cancellation during response body read', async () => {
  const invalid = transport(async () => response({ success: true }));
  await assert.rejects(invalid.pair('123456'), /未返回有效配对会话/);
  const controller = new AbortController();
  let finishBody;
  const live = transport(async () => ({ ok: true, status: 200,
    json: () => new Promise(resolve => { finishBody = resolve; }) }));
  const rejected = assert.rejects(live.pair('123456', controller.signal), /连接已取消/);
  await tick();
  controller.abort();
  await rejected;
  finishBody({ success: true, controlSession: { authenticated: true } });
});

test('the realtime transport starts with polling and can upgrade or fall back', () => {
  let settings;
  const live = transport(() => {}, { window: { io(options) {
    settings = options;
    return { on() {} };
  } } });
  live.connectSocket();
  assert.deepEqual(Array.from(settings.transports), ['polling', 'websocket']);
  assert.equal(settings.tryAllTransports, true);
});

test('closing a pairing attempt cancels it and ignores a duplicate or stale completion', async () => {
  const page = fs.readFileSync(new URL('../frontend/mobile-preview-kimi-k26.html', import.meta.url), 'utf8');
  const start = page.indexOf('var pairingAttempt=null');
  const end = page.indexOf('function disconnect(){', start);
  assert.ok(start >= 0 && end > start, 'pairing functions must exist in the active dashboard');
  const code = page.slice(start,end);
  const button = {};
  let finishPairing, signal, requests = 0, links = 0;
  const scope = {
    AbortController,
    state: { selectedDevice: {} },
    localize: word => word,
    $: () => button,
    $$: () => Array.from('123456', value => ({ value })),
    connectionTransport: async () => ({
      pair(_pin, activeSignal) {
        requests++;
        signal = activeSignal;
        return new Promise(resolve => { finishPairing = resolve; });
      },
      connect() { links++; }
    })
  };
  vm.runInNewContext(code, scope);
  scope.completePairing();
  scope.completePairing();
  await tick();
  assert.equal(requests, 1);
  scope.cancelPairingAttempt();
  assert.equal(signal.aborted, true);
  finishPairing();
  await tick();
  assert.equal(links, 0);
});

test('late session events cannot restore an old owner; read-only pages send no movement', () => {
  const live = transport(() => { throw new Error('Read-only page must not send HTTP commands'); });
  const sent = [];
  live.connected = true; live.socket = { connected: true, emit: (...event) => sent.push(event) };
  live.applyControlSession({ revision: 2, canControl: false });
  live.applyControlSession({ revision: 1, canControl: true }); live.drive({ x: 1, y: -1 });
  assert.equal(live.canControl, false); assert.deepEqual(sent, []);
  live.applyControlSession({ revision: 3, canControl: true }); live.drive({ x: 1, y: 0 });
  assert.equal(sent.length, 1);
  live.applyControlSession({ revision: 4, canControl: false });
  assert.equal(live.driveVector.x, 0); assert.equal(live.driveVector.y, 0);
});
