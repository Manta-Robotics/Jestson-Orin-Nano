import assert from 'node:assert/strict';
import test from 'node:test';
import { normalizeCinematography, cinemaOperatorStatus } from '../frontend/js/cinematography-panel.js';

const wire = {
    schema_version: 1, available: true, state: 'idle', can_start: true, can_set_p: true, p_enabled: false,
    position_source: 'uwb', gimbal_tracking_source: 'uwb', gimbal_source: 'uwb', uwb_distance_m: 3.2,
    mode: 'uwb_trail', modes: ['ppo', 'uwb_trail']
};

test('legacy mode fields cannot replace the PPO intent or UWB pointing status', () => {
    const data = normalizeCinematography({ ...wire, state: 'running', intent_mode: 'MOVE', intent_id: 3,
        intent_continued: true, executed_mode: 'STOP' });
    assert.equal('modes' in data, false);
    assert.equal('mode' in data, false);
    assert.equal(data.position_source, 'uwb');
    assert.equal(data.gimbal_tracking_source, 'uwb');
    assert.equal(data.uwb_distance_m, 3.2);
    assert.equal(cinemaOperatorStatus(data).intent, '延续移动取景 #3 · 零推进指令');
    assert.equal(cinemaOperatorStatus(data).camera, 'UWB 指向');
});

test('panel sends no mode and retains the resume token and vision controls', async t => {
    const elements = new Map(), requests = [];
    function element(id) {
        if (!elements.has(id)) elements.set(id, {
            dataset: {}, querySelector: element, setAttribute() {}, focus() {},
            addEventListener(key, fn) { this[key] = fn; }
        });
        return elements.get(id);
    }
    const panel = element('cinematographyPanel');
    const buttons = ['start', 'stop', 'resume'].map(name => {
        const button = element(name);
        button.dataset.cinemaAction = name;
        return button;
    });
    panel.querySelectorAll = selector => selector === '[data-cinema-action]' ? buttons : [];
    const transport = { mode: 'live', canControl: true, connected: true, on: () => () => {} };
    let snapshot = wire;
    async function request(url, options) {
        if (options.method === 'POST') {
            requests.push([url.split('/').at(-1), JSON.parse(options.body)]);
            snapshot = url.endsWith('/start') ? { ...wire, state: 'paused', can_resume: true, pause_id: 37 } : wire;
        }
        return { ok: true, json: async () => ({ success: true, data: snapshot }) };
    }
    globalThis.document = { getElementById: element, addEventListener() {} };
    globalThis.window = {
        MantaPreview: { state: { connected: true, transportMode: 'live' }, getTransport: () => transport },
        MantaAppTransport: { request },
        addEventListener(key, fn) { this[key] = fn; }
    };
    t.after(() => { window.pagehide?.(); delete globalThis.window; delete globalThis.document; });
    await import('../frontend/js/cinematography-panel.js?isolated-panel');
    const settle = () => new Promise(resolve => setImmediate(resolve));
    await settle();
    assert.doesNotMatch(panel.innerHTML, /cinematographyMode|近距跟拍/);
    assert.equal(element('#cinemaPositionSource').textContent, 'UWB 信标');
    assert.equal(element('#cinemaGimbalSource').textContent, 'UWB 信标');
    transport.canControl = false;
    await element('start').click();
    assert.equal(requests.length, 0);
    transport.canControl = true;
    await element('start').click();
    await settle();
    await element('resume').click();
    await settle();
    const vision = element('#cinematographyVision');
    vision.checked = true;
    await vision.change();
    assert.deepEqual(requests, [['start', {}], ['resume', { pause_id: 37 }], ['vision', { p_enabled: true, vision_target: 'swimmer' }]]);
});
