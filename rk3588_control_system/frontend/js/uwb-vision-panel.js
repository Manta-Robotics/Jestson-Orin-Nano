import { stereoVesselStartMode, stereoTargetStartBlocker } from './stereo-follow-start.js?v=20261221-3cam';
import { FUSION_DEFAULTS, evaluateUwbVision, validateFusionConfig } from './uwb-vision-core.js';
import { stereoTaskStatus } from './perception-task-status.js?v=20261202-stereo-face';

const host = document.getElementById('uwbVisionModule');
if (host) mountFusionPanel(host);

function mountFusionPanel(host) {
    const statuses = { disabled: '未启用', waiting: '等待有效定位', uwb_only: '使用 UWB 位置', stereo_only: '双目接管', fused: '融合位置有效', conflict: '位置冲突 · 回退 UWB' };
    const reasons = { disabled: '船体使用 UWB 距离与方位。可切换 UWB＋双目融合或独立双目定位。',
        stereo_unavailable: '双目深度无效或已过期，使用有效 UWB 位置。', low_confidence: '双目目标置信度不足，使用有效 UWB 位置。',
        uwb_unavailable: 'UWB 暂不可用，当前使用双目测得的距离和方位。',
        position_unavailable: 'UWB 和双目均无有效位置，暂停推进，等待定位恢复。',
        unsynchronized: 'UWB 与双目测量时间差过大，暂时使用 UWB 位置。',
        bearing_conflict: 'UWB 与双目方位不一致，暂时使用 UWB；请核对是否同一目标。',
        distance_conflict: 'UWB 与双目距离差过大，暂时使用 UWB；请核对目标与双目深度。',
        tracking: 'UWB 与双目相对位置共同参与船体定位；云台保持独立。' };
    host.innerHTML = `<div class="uv-controls">
      <div id="followSelectors" class="uv-controls">
      <label for="followPositionSource">跟随定位</label>
      <select id="followPositionSource" disabled><option value="uwb">仅 UWB</option><option value="fusion">UWB＋双目融合</option><option value="stereo">双目视觉</option></select>
      <label class="uv-target-control" for="followVisionTarget" hidden>识别目标 <select id="followVisionTarget"><option value="swimmer">泳者</option><option value="swim_cap">泳帽</option><option value="vessel">船体</option><option value="face" hidden disabled>人脸</option></select></label>
      </div><span class="uv-pill" data-uv="status" role="status">等待设备</span></div>
    <p class="uv-route" data-uv="route">船体定位：UWB</p>
    <p class="uv-task" data-uv="task" role="status" hidden></p>
    <p class="uv-guidance" data-uv="guidance" hidden></p>
    <p class="uv-message" data-uv="message" role="status"></p>
    <details id="followFusionOptions"><summary>定位详情与融合配置</summary>
    <div class="uv-content">
      <p class="uv-state-note" data-uv="reason"></p>
      <span class="uv-note" data-uv="mode"></span>
      <div class="uv-metrics"><div><small>目标距离</small><strong data-uv="distance">-- m</strong></div><div><small>目标方位</small><strong data-uv="bearing">--°</strong></div><div><small>前向 X</small><strong data-uv="x">-- m</strong></div><div><small>左向 Y</small><strong data-uv="y">-- m</strong></div></div>
      <div class="uv-sources"><article class="uv-source" data-uv="uwb-diagnostics"><header>UWB <span data-uv="uwb-health">等待</span></header><p>距离 <b data-uv="uwb-distance">--</b> · 方位 <b data-uv="uwb-bearing">--</b><br>测量年龄 <b data-uv="uwb-age">--</b></p></article><article class="uv-source"><header><span data-uv="vision-name">双目视觉</span> <span data-uv="vision-health">等待</span></header><p>距离 <b data-uv="vision-distance">--</b> · 置信度 <b data-uv="confidence">--</b><br>ID <b data-uv="track-id">--</b> · 测量年龄 <b data-uv="vision-age">--</b></p></article></div>

      <p class="uv-note" data-uv="source-note">UWB 信标与双目必须对应同一目标。</p>
      <section class="uv-radar-panel"><div class="uv-section-head"><strong>相对目标位置</strong><span data-uv="radar-range">量程 10 m</span></div><canvas class="uv-radar" data-uv="radar" aria-label="目标相对船体位置雷达图" role="img"></canvas><div class="uv-legend"><span data-uv="uwb-legend">● UWB</span><span data-uv="vision-legend">┄ 双目位置</span><span data-uv="result-legend">● 融合位置</span></div></section>
      <div class="uv-section-head" data-uv="fusion-diagnostics"><span>时间差 <b data-uv="skew">--</b></span><span>距离差 <b data-uv="distance-difference">--</b></span><span>双目贡献 <b data-uv="weight">--</b></span></div>
      <details class="uv-config"><summary>融合有效性与权重</summary><form class="uv-form">
        <div class="uv-fields">
          <label>最低双目置信度<input name="minConfidence" type="number" min="0.05" max="1" step="0.05" required></label>
          <label>双目融合权重<input name="visionWeight" type="number" min="0" max="1" step="0.05" required></label>
          <label>最大方位差 / °<input name="maxBearingDifferenceDeg" type="number" min="1" max="90" step="1" required></label>
          <label>最大距离差 / m<input name="maxDistanceDifferenceM" type="number" min="0.1" max="20" step="0.1" required></label>
          <label>最大时间差 / ms<input name="maxSkewMs" type="number" min="20" max="1000" step="10" required></label>
        </div><p class="uv-note">双目模块提供校准后的船体坐标；此处仅设置两路位置的接纳条件。</p>
        <button class="uv-btn" type="submit">保存融合配置</button>
      </form></details>
      <div data-uv="demo-controls" hidden><label class="uv-check">演示场景<select data-uv="scenario" class="uv-btn"><option value="normal">两路正常</option><option value="vision-lost">视觉丢失</option><option value="uwb-lost">UWB 丢失</option><option value="conflict">目标方位冲突</option><option value="stale">两路过期</option></select></label></div>
      <p class="uv-foot"><span data-uv="model"></span> · <span data-uv="clock"></span></p></div></details>`;
    const details = host.querySelector('#followFusionOptions');
    const source = host.querySelector('#followPositionSource');
    const form = host.querySelector('form');
    const visionTarget = host.querySelector('#followVisionTarget');
    const find = key => host.querySelector(`[data-uv="${key}"]`);
    const text = (key, value) => { find(key).textContent = value; };
    const format = (value, suffix = '', digits = 1) => Number.isFinite(value) ? value.toFixed(digits) + suffix : '--' + suffix;
    let readError = '';
    let payload, busy = false, dirty = false, timer, disposed = false, pollGeneration = 0;
    let mode, hasConfig = false, selected = false, selectedSource = 'uwb', enabling = null, available = false;
    let pendingAction, receivedAt = 0, frameExpiry;
    function markReceived(started) {
        receivedAt = started;
        clearTimeout(frameExpiry);
        if (selectedSource !== 'stereo' || !payload?.state?.result?.valid || isDemo()) return;
        const remaining = (payload.state.stereoRig?.ttlMs ?? (500 - payload.state.observation?.age_ms)) - (Date.now() - started);
        if (remaining > 0) frameExpiry = setTimeout(() => {
            if (payload?.state?.stereoRig) refreshRadar();
            window.dispatchEvent(new Event('manta-follow-position-change'));
        }, Math.ceil(remaining) + 1);
    }
    let lastConnection = false, pendingOpen = new URLSearchParams(location.search).get('module') === 'uwb-vision';
    let demoConfig = { ...FUSION_DEFAULTS }, demoSource = 'uwb', demoTarget = 'swimmer';
    function bridge() { return window.MantaPreview; }
    function transport() { return bridge()?.getTransport?.(); }
    function isDemo() { return bridge()?.state.transportMode === 'mock'; }
    function canControl() {
        const current = transport();
        return current?.connected && (isDemo() ? !current.experimentReadOnly : current.canControl);
    }
    function usesGimbal() { return false; }
    function requiresRelease() { return selectedSource !== 'uwb' || Boolean(enabling); }
    function open() {
        if (!bridge()?.state.connected) { pendingOpen = true; return; }
        bridge().showFollowView();
        details.open = true;
        details.querySelector('summary').focus();
    }
    async function setSource(nextSource, target = payload?.visionTarget || 'swimmer') {
        if (nextSource === 'uwb+vision' && target === 'face') target = 'swimmer';
        const started = Date.now();
        enabling = nextSource;
        try {
            if (isDemo()) {
                demoSource = nextSource; demoTarget = target;
                payload = demo();
            } else {
                payload = await request('/api/uwb-vision/follow-source', { source: nextSource, vision_target: target });
            }
            selectedSource = payload.followSource || 'uwb'; selected = selectedSource !== 'uwb';
            markReceived(started);
        } finally { enabling = null; }
    }
    async function release() {
        await pendingAction;
        if (!requiresRelease()) return;
        if (!canControl()) throw new Error('切回手动前请先获取控制权');
        clearTimeout(timer); pollGeneration++;
        if (busy) throw new Error('定位源正在切换，请稍后重试');
        busy = true; render();
        try { await setSource('uwb'); }
        finally { busy = false; render(); clearTimeout(timer); poll(); }
    }
    const vesselLabels = {tracking:'视觉测距', bearing_range:'视觉方位＋UWB 距离',
        uwb_only:'UWB 接替', predicting:'短时预测 · 仅显示', lost:'等待重新定位'};
    function vesselLabel(t) { return (t.camera ? '0'+t.camera+' · ' : '') + vesselLabels[t.mode]; }
    function position() {
        if (selectedSource === 'uwb+vision' && !isDemo() && payload?.visionTarget === 'vessel') {
            const t = payload?.state?.tracker;
            const elapsed = Date.now() - receivedAt;
            const valid = available && elapsed >= 0 && elapsed < Math.min(300,t?.ttlMs) && t?.display;
            const current = valid ? t : {mode:'lost',camera:null,ageMs:null};
            const display = valid ? {...t.display} : null;
            if (display) {
                const dt = Math.min(100,elapsed)/1000;
                display.xM += t.velocity[1]*dt;
                display.yM -= t.velocity[0]*dt;
                display.distanceM = Math.hypot(display.xM,display.yM);
                display.bearingDeg = Math.atan2(display.yM,display.xM)*180/Math.PI;
            }
            return {source:selectedSource, result:display, status:vesselLabel(current), tracker:current.mode,
                targetBoat:valid ? payload.state.targetBoat : null,
                ageMs: valid ? Math.round(current.ageMs+elapsed) : null};
        }
        if (selectedSource === 'stereo' && !isDemo() && payload?.visionTarget === 'vessel') {
            if (!available) return {source:selectedSource, result:null, last:null, status:'设备状态不可用'};
            const rig = payload.state?.stereoRig;
            if (rig) {
                const elapsed = Date.now() - receivedAt;
                const valid = available && elapsed >= 0 && elapsed < rig.ttlMs && payload.state.result?.valid;
                return {source:selectedSource, result:valid ? payload.state.result : null, last:null,
                    status:valid ? rig.label + ' · 实测' : '等待有效双目位置'};
            }
            const reading = window.MantaStereoPosition?.read();
            return {
                source: selectedSource, result: reading?.result ?? null, status: reading?.status,
                last: reading?.last ?? null,
            };
        }
        const result = payload?.state?.result;
        return { source: selectedSource, result: available && Date.now() - receivedAt <= 1500 && result?.valid !== false
            && (selectedSource !== 'stereo' || !startBlocked())
            && [result?.xM, result?.yM, result?.distanceM, result?.bearingDeg].every(Number.isFinite) ? result : null };
    }
    function startBlocked() {
        if (!selected) return null;
        if (selectedSource === 'stereo' && !available) return '双目状态暂不可用';
        if (selectedSource === 'stereo' && !isDemo())
            return stereoTargetStartBlocker(payload, Date.now() - receivedAt);
        if (payload?.can_start === false) return payload.start_blocker || '等待感知任务就绪';
        return null;
    }
    function stableVesselStart() {
        return !isDemo() && stereoVesselStartMode(payload);
    }
    // The shortcut uses the same transaction and lock as both selectors. It never starts propulsion.
    function selectStereoVessel() {
        if (!available || !canControl() || busy || bridge().followRequested() || bridge().state.driveMode !== 'auto') return;
        return action(() => setSource('stereo', 'vessel'));
    }
    function startOptions() {
        if (isDemo() || !available || busy || !payload?.visionTarget || selectedSource !== payload.followSource) return null;
        return { continuous: true, expected_observation: { source: selectedSource, target: payload.visionTarget } };
    }
    function selectionBlocker() {
        if (busy) return '正在更新定位设置';
        if (!available) return '等待定位服务';
        if (!canControl()) return '请先获取控制权';
        return null;
    }
    window.MantaFollowFusion = { open, usesGimbal, requiresRelease, release, position, startBlocked,
        stableVesselStart, selectStereoVessel, selectionBlocker, startOptions };
    function message(value) { text('message', value); }
    async function request(url, body) {
        const fetcher = window.MantaAppTransport?.request || window.fetch.bind(window);
        const response = await fetcher(url, { credentials: 'same-origin', cache: 'no-store', signal: AbortSignal.timeout(4000),
            ...(body === undefined ? {} : { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) }) });
        const result = await response.json();
        if (!response.ok || result.success === false) throw new Error(result.message || `请求失败 (${response.status})`);
        return result;
    }
    function demo() {
        const now = Date.now(), phase = now / 2300, bearing = 12 + Math.sin(phase) * 7;
        const distanceM = 5.8 + Math.sin(phase / 2) * 0.5;
        const scene = find('scenario').value;
        const angle = bearing + (scene === 'conflict' ? 55 : Math.sin(phase * 2) * 2);
        const uValid = !['uwb-lost', 'stale'].includes(scene), vValid = demoTarget !== 'vessel' && !['vision-lost', 'stale'].includes(scene);
        const state = { ...evaluateUwbVision({ now }), enabled: demoSource !== 'uwb',
            uwb: { valid: uValid, ageMs: uValid ? 70 : null, distanceM: uValid ? distanceM : null, bearingDeg: uValid ? bearing : null },
            vision: { valid: vValid, confidence: vValid ? .91 : null, ageMs: vValid ? 50 : null,
                distanceM: vValid ? distanceM + .2 : null, bearingDeg: vValid ? angle : null, trackId: vValid ? 7 : null } };
        const at = (a, d) => ({ xM: d * Math.cos(a * Math.PI / 180), yM: d * Math.sin(a * Math.PI / 180) });
        if (demoSource === 'uwb+vision') {
            state.status = uValid ? 'uwb_only' : 'waiting';
            state.reason = !uValid ? 'position_unavailable' : 'stereo_unavailable';
            if (!uValid && vValid && .91 >= demoConfig.minConfidence) {
                state.status = 'stereo_only'; state.reason = 'uwb_unavailable'; state.visionContribution = 1;
                state.result = { valid: true, source: 'stereo', distanceM: distanceM + .2,
                    bearingDeg: angle, ...at(angle, distanceM + .2) };
            }
            if (uValid) state.result = { valid: true, source: 'uwb', distanceM, bearingDeg: bearing, ...at(bearing, distanceM) };
            if (uValid && vValid) {
                state.skewMs = 20; state.distanceDifferenceM = .2;
                if (.91 < demoConfig.minConfidence) state.reason = 'low_confidence';
                else if (Math.abs(angle - bearing) > demoConfig.maxBearingDifferenceDeg) { state.status = 'conflict'; state.reason = 'bearing_conflict'; }
                else if (.2 > demoConfig.maxDistanceDifferenceM) { state.status = 'conflict'; state.reason = 'distance_conflict'; }
                else {
                    const w = demoConfig.visionWeight * .91, u = at(bearing, distanceM), v = at(angle, distanceM + .2);
                    const xM = u.xM * (1 - w) + v.xM * w, yM = u.yM * (1 - w) + v.yM * w;
                    state.status = 'fused'; state.reason = 'tracking'; state.visionContribution = w;
                    state.result = { valid: true, source: 'uwb+vision', xM, yM, distanceM: Math.hypot(xM, yM), bearingDeg: Math.atan2(yM, xM) * 180 / Math.PI };
                }
            }
        }
        if (demoSource === 'stereo') {
            const valid = vValid;
            state.status = valid ? 'stereo' : 'unavailable'; state.reason = valid ? 'stereo_ready' : 'stereo_unavailable';
            state.result = valid ? { valid: true, source: 'stereo', distanceM, bearingDeg: bearing, xM: distanceM * Math.cos(bearing * Math.PI / 180), yM: distanceM * Math.sin(bearing * Math.PI / 180) } : null;
            state.uwb = { valid: false };
            state.vision = { valid, confidence: valid ? .91 : null, ageMs: valid ? 50 : null, trackId: valid ? 7 : null, distanceM: valid ? distanceM : null };
        }
        return { success: true, followSource: demoSource, visionTarget: demoTarget, model: '演示模型（无真实推理）', config: demoConfig, state,
            can_start: demoTarget !== 'vessel' || demoSource === 'uwb', start_blocker: '船体模型待配置，等待双目',
            perception_task: demoSource === 'uwb' ? null : { target_type: demoTarget, state: vValid ? 'ready' : 'requested', ready: vValid, position_ready: vValid,
                loaded: demoTarget === 'vessel' ? null : { target_type: demoTarget, state: 'ready', model_id: 'interface_demo' } } };
    }
    function fillConfig(config) {
        for (const node of form.elements) {
            if (!(node.name in config)) continue;
            if (node.type === 'checkbox') node.checked = config[node.name]; else node.value = config[node.name];
        }
    }
    function render() {
        const state = payload?.state, config = payload?.config;
        if (!state) return;
        const demoMode = isDemo();
        const stereo = selectedSource === 'stereo';
        const task = stereoTaskStatus(payload.perception_task, payload.visionTarget);
        find('task').hidden = !selected;
        const follow = bridge()?.state.uwbFollow;
        const searching = follow?.continuousFollow && follow.status === 'searching_target';
        const idle = !demoMode && !bridge().followRequested() && !payload.perception_task?.owners?.includes('follow');
        text('task', idle ? '点击启动跟随后开始识别' : searching
            ? follow.reason === 'follow_target_changed' ? '目标已变化，等待原目标。请停止后再更换目标。'
                : '推进已停止，定位确认后自动武装并跟随' : task.text);
        find('task').dataset.phase = task.phase;
        const result = state.result?.valid === false ? null : state.result;
        text('vision-name', '双目视觉');
        for (const key of ['uwb-diagnostics', 'uwb-legend', 'vision-legend', 'fusion-diagnostics']) find(key).hidden = stereo;
        text('result-legend', stereo || state.status === 'stereo_only' ? '● 双目位置' : '● 融合位置');
        text('status', !available ? '状态未知' : !selected ? 'UWB 定位' : idle ? '等待启动' : searching ? '持续搜索中' : state.status === 'stereo' ? '双目相对位置有效' : statuses[state.status] || '等待数据');
        find('status').dataset.status = available ? state.status : 'unknown';
        const guidance = { 'uwb+vision': '采用 UWB＋双目融合位置', stereo: '采用双目相对位置', uwb: '采用 UWB 位置', unavailable: '等待有效测距' };
        const actual = !demoMode && selected && available && bridge().followRequested()
            && follow?.followSource === selectedSource && guidance[follow.guidanceSource];
        find('guidance').hidden = !actual;
        const camera = actual && follow.guidanceSource === 'stereo' && follow.consumedObservation?.camera_label;
        text('guidance', actual ? '当前船控 · ' + (camera || actual) : '');
        text('mode', demoMode ? '演示数据 · 不连接硬件' : '设备实时数据');
        text('distance', format(result?.distanceM, ' m', 2)); text('bearing', format(result?.bearingDeg, '°'));
        text('x', format(result?.xM, ' m', 2)); text('y', format(result?.yM, ' m', 2));
        text('confidence', Number.isFinite(state.vision.confidence) ? Math.round(state.vision.confidence * 100) + '%' : '--');
        text('vision-distance', format(state.vision.distanceM, ' m', 2));
        text('uwb-distance', format(state.uwb.distanceM, ' m', 2)); text('uwb-bearing', format(state.uwb.bearingDeg, '°'));
        text('uwb-age', format(state.uwb.ageMs, ' ms', 0)); text('vision-age', format(state.vision.ageMs, ' ms', 0));
        text('uwb-health', state.uwb.valid ? '● 有效' : '○ 不可用'); text('vision-health', state.vision.valid ? '● 有效' : '○ 不可用');
        text('track-id', state.vision.trackId ?? '--'); text('skew', format(state.skewMs, ' ms', 0));
        text('distance-difference', format(state.distanceDifferenceM, ' m', 2));
        text('weight', ['fused', 'stereo_only'].includes(state.status) ? Math.round(state.visionContribution * 100) + '%' : '--');
        text('reason', stereo ? (state.result?.valid ? '双目提供米制相对位置，船体控制不依赖 UWB。' : '等待双目有效深度与相对位置；不会自动切换 UWB。') : reasons[state.reason] || '等待有效数据');
        find('reason').dataset.error = String(state.status === 'conflict');
        text('model', '模型：' + (payload.model || '等待接入'));
        text('clock', Number.isFinite(state.evaluatedAt) ? new Date(state.evaluatedAt).toLocaleTimeString('zh-CN') + (demoMode ? ' · 模拟' : ' · 设备更新') : '等待设备采样');
        text('route', stereo ? '船体定位：双目视觉 → 相对位置 → 跟随控制' : selectedSource === 'uwb+vision' ? '船体定位：UWB＋双目相对位置融合 · 云台独立控制' : '船体定位：UWB 距离与方位');
        if (state.stereoRig && !idle && available) {
            const rig = state.stereoRig;
            const why = {need_pair:'等待两路一致位置',calibration_missing:'安装标定不可用',measured:'实测', waiting_task:'等待模型', no_position:'等待有效测距', too_close:'距离过近',
                conflict:'多路位置不一致', confirming_handoff:'切换相机确认中', position_jump:'位置跳变',
                track_changed:'等待原目标', no_frame:'暂无帧', stale:'帧过期', no_target:'未检出',
                ambiguous:'目标不唯一', no_depth:'无深度', low_confidence:'低置信度', preview_only:'仅预览',
                no_match:'未匹配', match_rejected:'匹配未通过', depth_range:'视差或距离无效',
                outside:'范围外', untracked:'未锁定', box_rejected:'框不合格', source_mismatch:'来源不符',
                replayed:'重复或乱序', pending:'待推理', expired:'超时', loading:'加载中'};
            const label = rig.label ? rig.label + ' · 实测' : why[rig.reason] || '等待有效位置';
            text('route', '纯双目跟随 · ' + label);
            text('reason', rig.channels.map(d=>d.label.slice(0,2)+' '+(why[d.reason] || '待确认')).join('　') || label);
            if (!searching) {
                text('status', label);
                text('task', rig.label ? '船体位置来自 ' + rig.label : label);
                find('task').dataset.phase = rig.label ? 'ready' : 'waiting';
            }
        }
        if (state.tracker) {
            const label = vesselLabel(state.tracker);
            const boat=state.targetBoat;
            const ground=Number.isFinite(boat?.speedMps);
            const speed=ground?boat.speedMps:boat?.relativeSpeedMps;
            const course=ground?boat.courseDeg:boat?.relativeCourseDeg;
            text('route', '目标船 · '+ label + (Number.isFinite(speed) ?
                (ground?' · 对地 ':' · 相对 ')+speed.toFixed(2)+' m/s'+(Number.isFinite(course)?' · 运动方向 '+Math.round(course)+'°':'')
                :' · 视觉优先，UWB 接替'));
            text('weight', state.tracker.mode === 'bearing_range' ? '仅方位' : state.tracker.mode === 'tracking' ? '100%' : '--');
            text('reason', label + (state.tracker.ageMs == null ? '' : ' · 实测距今 ' + Math.round(state.tracker.ageMs) + ' ms'));
            if (!idle && available) text('status', label);
        }
        const weight = form.elements.namedItem('visionWeight');
        if (weight) weight.closest('label').hidden = Boolean(state.tracker);
        text('source-note', state.tracker ? '两路都失效时暂停推进。蓝色预测点仅供查看，最长显示到最后一次实测后 0.4 秒。' : stereo ? '双目深度无效或过期时停止船体输出；二维框不会转换成距离。' : 'UWB 信标与双目必须对应同一目标。融合时一路失效就使用另一路，两路均无有效位置时暂停推进。');
        source.value = selectedSource === 'uwb+vision' ? 'fusion' : selectedSource;
        source.disabled = busy || !available || !canControl() || bridge().followRequested();
        source.title = bridge().followRequested() ? '停止船体跟随后可切换定位' : '';
        if (source.title) text('route', find('route').textContent + ' · 停止跟随后可切换');
        visionTarget.closest('label').hidden = !selected;
        const faceOption = visionTarget.querySelector('[value="face"]');
        faceOption.hidden = faceOption.disabled = !stereo;
        visionTarget.value = [...visionTarget.options].some(option => !option.disabled && option.value === payload.visionTarget)
            ? payload.visionTarget : 'swimmer';
        visionTarget.disabled = source.disabled;
        host.querySelector('.uv-config').hidden = stereo;
        for (const field of form.elements) field.disabled = busy || !available || !canControl() || bridge().followRequested();
        find('demo-controls').hidden = !demoMode;
        if (!dirty && !hasConfig && available) { fillConfig(config); hasConfig = true; }
        refreshRadar();
        window.dispatchEvent(new Event('manta-follow-position-change'));
    }
    function refreshRadar() {
        if (!disposed && payload?.state && details.open && !host.hidden && host.offsetWidth) drawRadar(payload.state);
    }
    window.addEventListener('manta-stereo-position-change', refreshRadar);

    function canvasContext(canvas) {
        const rect = canvas.getBoundingClientRect(), ratio = Math.min(devicePixelRatio || 1, 2);
        const width = Math.max(1, rect.width), height = Math.max(1, rect.height);
        const pixelWidth = Math.round(width * ratio), pixelHeight = Math.round(height * ratio);
        if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
            canvas.width = pixelWidth;
            canvas.height = pixelHeight;
        }
        const ctx = canvas.getContext('2d');
        ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
        ctx.clearRect(0, 0, width, height);
        return { ctx, width, height };
    }
    function drawRadar(state) {
        const { ctx, width, height } = canvasContext(find('radar'));
        const cx = width / 2, cy = height / 2, radius = Math.max(1, Math.min(width / 2 - 38, height / 2 - 22));
        const vessel = selectedSource === 'stereo' && !isDemo() && payload?.visionTarget === 'vessel' ? position() : null;
        const result = vessel ? vessel.result ?? vessel.last : state.result;
        if (vessel) {
            text('result-legend', vessel.last ? '● 上次实测 · 补 1 帧' : result ? '● 双目实测' : '○ 暂无双目位置');
        }
        const range = Math.max(10, Math.ceil(Math.max(vessel ? 0 : state.uwb.distanceM || 0, result?.distanceM || 0) / 5) * 5);
        text('radar-range', '量程 ' + range + ' m');
        ctx.strokeStyle = '#29434d'; ctx.lineWidth = 1; ctx.fillStyle = '#738e9e'; ctx.font = '9px monospace';
        for (let ring = 1; ring <= 3; ring++) { ctx.beginPath(); ctx.arc(cx, cy, radius * ring / 3, 0, Math.PI * 2); ctx.stroke(); }
        ctx.beginPath(); ctx.moveTo(cx - radius, cy); ctx.lineTo(cx + radius, cy); ctx.moveTo(cx, cy - radius); ctx.lineTo(cx, cy + radius); ctx.stroke();
        ctx.fillText('前 +X', cx - 15, cy - radius - 7); ctx.fillText('左 +Y', cx - radius - 32, cy + 3); ctx.fillText('右 −Y', cx + radius + 4, cy + 3);
        function point(bearing, distance, color) {
            const radians = bearing * Math.PI / 180, r = distance / range * radius;
            const x = cx - Math.sin(radians) * r, y = cy - Math.cos(radians) * r;
            ctx.strokeStyle = color; ctx.fillStyle = color; ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(x, y); ctx.stroke();
            ctx.beginPath(); ctx.arc(x, y, 4, 0, Math.PI * 2); ctx.fill();
        }
        if (!vessel) {
            if (state.vision.valid && Number.isFinite(state.vision.bearingDeg) && Number.isFinite(state.vision.distanceM)) { ctx.setLineDash([3, 5]); point(state.vision.bearingDeg, state.vision.distanceM, '#c9b6ff88'); ctx.setLineDash([]); }
            if (state.uwb.valid) point(state.uwb.bearingDeg, state.uwb.distanceM, '#7dbce9');
        }
        if (result && (vessel || ['uwb+vision', 'stereo'].includes(result.source)) && result.valid !== false) {
            point(result.bearingDeg, result.distanceM, '#77e3ba');
        }
        ctx.fillStyle = '#d5ede5'; ctx.beginPath(); ctx.moveTo(cx, cy - 6); ctx.lineTo(cx + 4, cy + 5); ctx.lineTo(cx - 4, cy + 5); ctx.closePath(); ctx.fill();
    }
    async function poll() {
        if (disposed) return;
        const started = Date.now();
        const generation = ++pollGeneration;
        const connected = Boolean(transport()?.connected);
        const nextMode = isDemo() ? 'demo' : 'live';
        if (nextMode !== mode || connected !== lastConnection) {
            mode = nextMode; lastConnection = connected; dirty = false; hasConfig = false;
            if (!connected) { demoSource = 'uwb'; selectedSource = 'uwb'; selected = false; details.open = false; }
            message('');
        }
        try {
            const next = !connected ? { model: '等待设备', config: FUSION_DEFAULTS, state: evaluateUwbVision() }
                : isDemo() ? demo() : await request('/api/uwb-vision/state');
            if (generation !== pollGeneration || connected !== Boolean(transport()?.connected)) return;
            if (readError && find('message').textContent === readError) message('');
            readError = '';
            available = connected;
            selectedSource = connected && ['uwb+vision', 'stereo'].includes(next.followSource) ? next.followSource : 'uwb';
            selected = selectedSource !== 'uwb';
            payload = next;
            markReceived(started);
            if (pendingOpen && connected && bridge()?.state.connected) { pendingOpen = false; open(); }
            render();
        } catch (error) {
            if (generation !== pollGeneration) return;
            available = false;
            payload = { ...payload, model: '设备暂不可用', config: payload?.config || FUSION_DEFAULTS, state: evaluateUwbVision() };
            readError = '设备数据读取失败：' + error.message;
            render(); message(readError);
        } finally {
            if (!disposed && generation === pollGeneration) { clearTimeout(timer); timer = setTimeout(poll, (payload?.state?.tracker || payload?.state?.stereoRig) && !document.hidden ? 90 : selectedSource === 'stereo' && !host.hidden ? 150 : host.hidden || !details.open ? 900 : 250); }
        }
    }
    async function action(work) {
        if (busy) return;
        clearTimeout(timer); pollGeneration++;
        busy = true; message(''); render();
        try { pendingAction = work(); await pendingAction; } catch (error) { message(error.message); }
        finally { busy = false; pendingAction = null; render(); clearTimeout(timer); poll(); }
    }
    details.addEventListener('toggle', () => { if (!busy) { clearTimeout(timer); poll(); } });
    source.addEventListener('change', () => {
        const nextSource = source.value === 'fusion' ? 'uwb+vision' : source.value;
        if (!canControl() || !available || busy || bridge().followRequested()) { render(); return; }
        action(() => setSource(nextSource));
    });
    visionTarget.addEventListener('change', () => {
        const nextTarget = visionTarget.value;
        if (!canControl() || !available || busy || bridge().followRequested()) { render(); return; }
        action(() => setSource(selectedSource, nextTarget));
    });
    form.addEventListener('input', () => { dirty = true; });
    form.addEventListener('submit', event => { event.preventDefault(); action(async () => {
        if (!available || !canControl()) throw new Error('请先在主控制网页配对并获取控制权');
        const next = {};
        for (const field of form.elements) if (field.name) next[field.name] = field.type === 'checkbox' ? field.checked : Number(field.value);
        validateFusionConfig(next);
        if (isDemo()) { demoConfig = { ...demoConfig, ...next }; payload = demo(); }
        else payload = await request('/api/uwb-vision/config', next);
        dirty = false; hasConfig = false; message(isDemo() ? '演示配置已更新，不会写入设备。' : '融合配置已保存到设备。');
    }); });
    find('scenario').addEventListener('change', () => { clearTimeout(timer); poll(); });
    window.addEventListener('resize', () => { if (details.open && !host.hidden && host.offsetWidth && payload) drawRadar(payload.state); });
    setInterval(() => {
        if (!disposed && !document.hidden && payload?.state?.tracker)
            window.dispatchEvent(new Event('manta-vessel-radar'));
    }, 50);
    window.addEventListener('pagehide', () => { disposed = true; pollGeneration++; clearTimeout(timer); clearTimeout(frameExpiry); });
    window.addEventListener('pageshow', event => { if (event.persisted) { disposed = false; poll(); } });
    poll();
}
