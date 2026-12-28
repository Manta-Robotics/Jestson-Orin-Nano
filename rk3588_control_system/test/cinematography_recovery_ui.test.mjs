import assert from 'node:assert/strict';
import test from 'node:test';
import { normalizeCinematography, cinemaOperatorStatus, canRequestCinematography } from '../frontend/js/cinematography-panel.js';

const owner = { mode: 'live', connected: true, canControl: true };
const wire = { schema_version: 1, available: true, state: 'starting', can_start: true, can_stop: true,
    can_set_p: true, p_enabled: false, can_resume: true, pause_id: 31, policy_ready: false, gimbal_source: 'uwb' };
const briefly = { active: true, source: 'gimbal_age', reason: '云台反馈延迟', elapsed_ms: 550, remaining_ms: 2700, stage: 'waiting' };
const last = { source: 'decision_age', reason: '策略超时', duration_ms: 780, age_ms: 200, outcome: 'recovered' };

test('all five active delays warn about possible automatic propulsion and only allow an owner to stop', () => {
    for (const [source, label] of Object.entries({
        gimbal_age: '云台', decision_age: '决策', camera_timeout: '取帧', observation_gap: '不连续', worker_timeout: '推理'
    })) {
        const data = normalizeCinematography({ ...wire, recovery: { ...briefly, source, reason: '' }, last_recovery: last });
        const ui = cinemaOperatorStatus(data);
        assert.ok(ui.notice.includes(label));
        assert.match(ui.notice, /推进暂停.*可能自动恢复推进.*停止运镜/);
        assert.doesNotMatch(ui.notice, /已自动恢复/);
        assert.match(ui.intent, /等待.*2.7/);
        assert.match(ui.camera, /UWB 指向/);
        for (const action of ['start', 'vision', 'resume']) assert.equal(canRequestCinematography(data, owner, action), false);
        assert.equal(canRequestCinematography(data, owner, 'stop'), true);
        assert.equal(canRequestCinematography(data, { ...owner, canControl: false }, 'stop'), false);
    }
});

test('verifying and zero remaining time cannot report success before the board does', () => {
    const data = normalizeCinematography({ ...wire, recovery: { ...briefly, stage: 'verifying', remaining_ms: 0 } });
    const ui = cinemaOperatorStatus(data);
    assert.match(ui.intent, /核验/);
    assert.match(ui.notice, /推进暂停/);
    assert.equal(data.can_resume, false);
    assert.equal(data.pause_id, null);
    assert.ok(!cinemaOperatorStatus(normalizeCinematography(wire)).notice);
});

test('a short pause missed between polls remains visible until cleared by the board', () => {
    const status = last_recovery => cinemaOperatorStatus(normalizeCinematography({ ...wire, state: 'running',
        intent_mode: 'MOVE', last_recovery }));
    const ui = status(last);
    assert.match(ui.notice, /决策.*0.8 秒.*已自动恢复/);
    assert.equal(ui.intent, '移动取景');
    assert.ok(!status(null).notice);
    assert.ok(!status({ ...last, outcome: 'invalid' }).notice);
});

test('manual pause supersedes an earlier recovery and still requires the real pause ID', () => {
    const data = normalizeCinematography({ ...wire, state: 'paused', recovery: briefly, last_recovery: { ...last, outcome: 'manual' } });
    const ui = cinemaOperatorStatus(data);
    assert.match(ui.notice, /手动/);
    assert.doesNotMatch(ui.notice, /可能自动恢复|已自动恢复/);
    assert.equal(data.pause_id, 31);
    assert.equal(data.can_resume, true);
    assert.equal(ui.intent, '等待手动继续');
    assert.ok(!cinemaOperatorStatus(normalizeCinematography({ ...wire, state: 'paused', last_recovery: last })).notice);
});

test('mounted panel warns, clears only on board feedback, and never issues an automatic command', async t => {
    const dom = new Map();
    function find(id) {
        if (!dom.has(id)) dom.set(id, { dataset: {}, focus() {}, setAttribute() {}, querySelector: find,
            addEventListener(name, fn) { this[name] = fn; } });
        return dom.get(id);
    }
    const panel = find('cinematographyPanel');
    const actions = ['start', 'resume', 'stop'].map(name => {
        find(name).dataset.cinemaAction = name;
        return find(name);
    });
    panel.querySelectorAll = selector => selector === '[data-cinema-action]' ? actions : [];
    let next = { ...wire, recovery: briefly };
    const posts = [];
    const transport = { ...owner, on(name,fn) { this[name] = fn; return () => {}; } };
    t.mock.method(globalThis, 'setInterval', fn => { transport.poll = fn; });
    globalThis.document = { getElementById: find, addEventListener() {} };
    globalThis.window = {
        MantaPreview: { state: { connected: true, transportMode: 'live' }, getTransport: () => transport },
        MantaAppTransport: { request: async (url, options) => {
            if (options.method === 'POST') posts.push(url);
            return { ok: true, json: async () => ({ success: true, data: next }) };
        }},
        addEventListener(event, fn) { this[event] = fn; }
    };
    t.after(() => { window.pagehide?.(); delete globalThis.window; delete globalThis.document; });
    await import('../frontend/js/cinematography-panel.js?recovery-notice');
    await new Promise(resolve => setImmediate(resolve));
    const banner = find('#cinematographyRecoveryNotice');
    assert.match(panel.innerHTML, /id="cinematographyRecoveryNotice" role="alert"/);
    assert.equal(banner.hidden, false);
    assert.match(banner.textContent, /可能自动恢复推进/);
    assert.equal(find('resume').hidden, true);
    assert.equal(find('stop').disabled, false);
    assert.equal(find('#cinematographyVision').disabled, true);
    next = { ...wire, state: 'running', last_recovery: last };
    await transport.cinemaChanged();
    assert.match(banner.textContent, /运镜已自动恢复/);
    next.last_recovery = null;
    await transport.poll();
    assert.equal(banner.hidden, true);
    next = { ...wire, state: 'paused', last_recovery: { ...last, outcome: 'manual' } };
    await transport.poll();
    assert.match(banner.textContent, /手动确认/);
    assert.equal(find('resume').hidden, false);
    assert.deepEqual(posts, []);
});

import fs from 'node:fs';
import vm from 'node:vm';
test('only the current dashboard socket wakes a state refresh',()=>{
    const sockets=[];
    const scope={window:{io(){const handlers={};sockets.push(handlers);return {on:(k,f)=>{handlers[k]=f;}};}},
      console,Date,performance,AbortController,setTimeout,clearTimeout,setInterval,clearInterval};
    vm.runInNewContext(fs.readFileSync(new URL('../frontend/js/manta-app-transport.js',import.meta.url),'utf8'),scope);
    const live=scope.window.MantaAppTransport.create('live');
    let wakes=0;live.on('cinemaChanged',()=>wakes++);
    live.connectSocket();live.connectSocket();
    sockets[0].cinematography_changed();assert.equal(wakes,0);
    sockets[1].cinematography_changed();assert.equal(wakes,1);
});
