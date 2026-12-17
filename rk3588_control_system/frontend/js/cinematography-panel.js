import { perceptionTargetNames as targetNames, perceptionTargetName, stereoTaskStatus, gimbalModelStatus } from './perception-task-status.js';

const endpoint = '/api/cinematography';
const unavailable = Object.freeze({
    schema_version: 1, available: false, state: 'unavailable', mode: null, modes: [],
    reason: '自主运镜服务不可用', can_start: false, can_stop: false, can_set_p: false,
    p_enabled: null, vision_target: 'swimmer', vision_targets: { swimmer: { available: false, reason: null }, swim_cap: { available: false, reason: '泳帽跟踪模型待接入' }, vessel: { available: false, reason: '船体模型待配置' } },
    target_state: null, intent_mode: null, executed_mode: null, gimbal_source: null,
    position_source: null, gimbal_tracking_source: null, target_distance_m: null, uwb_distance_m: null,
    perception_task: null, gimbal_model: null, scene: null
});
const states = { unavailable: '未就绪', idle: '待机', starting: '启动中', running: '运镜中', stopping: '停止中', stopped: '已停止', failed: '异常', fault: '已中止', error: '异常' };
const targets = {
    detected: '已检测到一名泳者', coasting: '视觉预测中', uwb: '使用 UWB 信标',
    searching: '正在寻找泳者', lost: '已丢失目标', idle: '尚未跟踪'
};
const intents = { MOVE: '移动取景', RELATIVE_HOLD: '保持相对位置', WORLD_HOLD: '原地保持', STOP: '停机' };
const blockers = {
    pixhawk_offline: '等待飞控连接',
    uwb_stale: '等待新的 UWB 距离与方位',
    uwb_untrusted: 'UWB 测量暂未通过质量检查',
    stereo_unavailable: '等待双目目标位置',
    imu_stale: '等待飞控航向数据',
    pilot_steering_not_ready: '等待飞控转向配置',
    holding_distance: '目标太近，船体已暂停跟随，云台继续跟踪',
    target_identity_changed: 'UWB 目标信标已变化'
};
const sceneRanges = [2, 5, 10, 20, 50, 100, 200];

function finite(value) { return typeof value === 'number' && Number.isFinite(value) ? value : null; }
function point(value) {
    const north_m = finite(value?.north_m), east_m = finite(value?.east_m);
    return north_m === null || east_m === null ? null : { north_m, east_m };
}
function visionSpec(value, fallback) {
    return { available: value?.available === true || (value === undefined && fallback), reason: typeof value?.reason === 'string' ? value.reason : null };
}

export function normalizeCinemaScene(value, receivedAt = Date.now()) {
    if (!value || !['boat_origin_ne', 'boat_origin_frd'].includes(value.frame)) return null;
    const boatHeading = finite(value.boat?.heading_deg);
    const gimbal = value.gimbal || {};
    const vesselFrame = value.frame === 'boat_origin_frd';
    return {
        status: value.status === 'live' ? 'live' : 'unavailable',
        source: typeof value.source === 'string' ? value.source : null,
        frame: value.frame, sample_at_ms: finite(value.sample_at_ms), age_ms: finite(value.age_ms), received_at_ms: receivedAt,
        boat: { north_m: 0, east_m: 0, heading_deg: boatHeading },
        // The plot uses north/east as its vertical/horizontal fields.
        swimmer: vesselFrame ? point({ north_m: value.swimmer?.forward_m, east_m: value.swimmer?.right_m }) : point(value.swimmer),
        relative_bearing_deg: finite(value.relative_bearing_deg),
        trail: (Array.isArray(value.trail) ? value.trail : []).slice(-60).map(sample => {
            const position = point(sample);
            return position ? { ...position, at_ms: finite(sample.at_ms) } : null;
        }).filter(Boolean),
        gimbal: {
            valid: gimbal.valid === true, yaw_relative_deg: finite(gimbal.yaw_relative_deg),
            pitch_deg: finite(gimbal.pitch_deg), sample_at_ms: finite(gimbal.sample_at_ms), age_ms: finite(gimbal.age_ms)
        }
    };
}

export function cinemaScenePlot(scene, now = Date.now()) {
    const age = scene?.age_ms === null || scene?.age_ms === undefined
        ? (scene?.sample_at_ms == null ? Infinity : now - scene.sample_at_ms)
        : scene.age_ms + Math.max(0, now - (scene.received_at_ms ?? now));
    if (scene?.status !== 'live' || !scene.swimmer || !Number.isFinite(age) || age < -1000 || age > 2500) return null;
    const samples = scene.trail.filter(sample => Number.isFinite(sample.north_m) && Number.isFinite(sample.east_m));
    const maxDistance = Math.max(1, ...[...samples, scene.swimmer].map(sample => Math.hypot(sample.north_m, sample.east_m)));
    const range_m = sceneRanges.find(range => range >= maxDistance * 1.2) || Math.ceil(maxDistance * 1.2 / 100) * 100;
    const scale = 96 / range_m;
    const project = sample => ({ x: 180 + sample.east_m * scale, y: 132 - sample.north_m * scale });
    const swimmer = project(scene.swimmer);
    const trail = samples.map(project);
    const heading = scene.frame === 'boat_origin_frd' ? 0 : scene.boat.heading_deg;
    const yaw = scene.gimbal.valid ? scene.gimbal.yaw_relative_deg : null;
    const aim = heading === null || yaw === null ? null : (() => {
        const radians = (heading + yaw) * Math.PI / 180;
        return { x: 180 + Math.sin(radians) * 88, y: 132 - Math.cos(radians) * 88 };
    })();
    return { range_m, swimmer, trail, heading, aim, distance_m: Math.hypot(scene.swimmer.north_m, scene.swimmer.east_m),
        bearing_deg: (Math.atan2(scene.swimmer.east_m, scene.swimmer.north_m) * 180 / Math.PI + 360) % 360 };
}

export function normalizeCinematography(data) {
    if (data?.schema_version !== 1 || data.available !== true) {
        return { ...unavailable, reason: typeof data?.reason === 'string' && data.reason || unavailable.reason };
    }
    const modes = (Array.isArray(data.modes) ? data.modes : []).filter(mode => typeof mode === 'string' && mode.trim() !== '');
    return {
        ...unavailable, available: true, state: typeof data.state === 'string' ? data.state : 'unknown',
        mode: typeof data.mode === 'string' ? data.mode : null, reason: typeof data.reason === 'string' ? data.reason : '',
        modes: [...new Set(modes)], can_start: data.can_start === true, can_stop: data.can_stop === true,
        p_enabled: typeof data.p_enabled === 'boolean' ? data.p_enabled : null,
        can_set_p: data.can_set_p === true && typeof data.p_enabled === 'boolean',
        target_state: Object.hasOwn(targets, data.target_state) ? data.target_state : null,
        intent_mode: Object.hasOwn(intents, data.intent_mode) ? data.intent_mode : null,
        executed_mode: Object.hasOwn(intents, data.executed_mode) ? data.executed_mode : null,
        gimbal_source: ['uwb', 'mono', 'yolo'].includes(data.gimbal_source) ? data.gimbal_source : null,
        position_source: ['stereo', 'uwb'].includes(data.position_source) ? data.position_source : null,
        gimbal_tracking_source: ['mono', 'uwb'].includes(data.gimbal_tracking_source) ? data.gimbal_tracking_source : null,
        target_distance_m: Number.isFinite(data.target_distance_m) && data.target_distance_m > 0 ? data.target_distance_m : null,
        uwb_distance_m: Number.isFinite(data.uwb_distance_m) && data.uwb_distance_m > 0 ? data.uwb_distance_m : null,
        vision_target: Object.hasOwn(targetNames, data.vision_target) ? data.vision_target : 'swimmer',
        vision_targets: { swimmer: visionSpec(data.vision_targets?.swimmer, true), swim_cap: visionSpec(data.vision_targets?.swim_cap, false), vessel: visionSpec(data.vision_targets?.vessel, false) },
        perception_task: data.perception_task && typeof data.perception_task === 'object' ? data.perception_task : null,
        gimbal_model: data.gimbal_model && typeof data.gimbal_model === 'object' ? data.gimbal_model : null,
        scene: normalizeCinemaScene(data.scene)
    };
}

export function cinematographyTargetLabel(data) {
    if (data.p_enabled && data.gimbal_model?.configured === false) return `等待${perceptionTargetName(data.vision_target)}模型配置`;
    if (!data.p_enabled && data.target_state === 'searching') return '正在搜索 UWB 信标';
    const label = data.vision_target !== 'swimmer' && data.p_enabled
        ? ({ detected: '已检测到' + targetNames[data.vision_target], searching: '正在寻找' + targetNames[data.vision_target] }[data.target_state] || targets[data.target_state] || '—')
        : targets[data.target_state] || '—';
    return ['detected', 'coasting'].includes(data.target_state) && data.gimbal_source === 'uwb' ? label + '，云台使用 UWB' : label;
}

export function canRequestCinematography(data, transport, action) {
    const key = { start: 'can_start', stop: 'can_stop', vision: 'can_set_p' }[action];
    return Boolean(key && data?.available === true && data[key] === true
        && transport?.connected && (transport.mode === 'mock' || (transport.mode === 'live' && transport.canControl === true)));
}

function mount(preview, request) {
    const panel = document.getElementById('cinematographyPanel');
    panel.innerHTML = `
      <header class="cinema-heading">
        <div><h2 id="cinematographyTitle" tabindex="-1">自主运镜</h2><p>相机画面与目标相对态势</p></div>
        <span id="cinematographyStatus" role="status"></span>
      </header>
      <div class="cinema-workbench">
        <section class="cinema-scene" aria-labelledby="cinemaSceneTitle">
          <div class="cinema-section-heading"><div><h3 id="cinemaSceneTitle">本船与目标</h3><p id="cinemaSceneOrientation">以本船为中心，北向朝上</p></div><span id="cinemaSceneSource" class="cinema-source">等待数据</span></div>
          <div class="cinema-plot" id="cinemaPlot">
            <svg id="cinemaSceneSvg" viewBox="0 0 360 264" role="img" aria-label="本船与目标相对位置、目标轨迹及云台指向">
              <g class="cinema-chart-grid" aria-hidden="true">
                <circle cx="180" cy="132" r="96"></circle><circle cx="180" cy="132" r="48"></circle>
                <path d="M180 36v192M84 132h192"></path>
              </g>
              <text class="cinema-compass" id="cinemaPlotUp" x="180" y="23" text-anchor="middle">北</text>
              <text class="cinema-compass" id="cinemaPlotRight" x="300" y="136">东</text>
              <path id="cinemaTrail" class="cinema-trail" d=""></path>
              <line id="cinemaAim" class="cinema-aim" x1="180" y1="132" x2="180" y2="132" hidden></line>
              <g id="cinemaBoat" class="cinema-boat" transform="translate(180 132)"><path d="M0 -19L12 14Q0 20 -12 14Z"></path><path d="M0 -14V10"></path></g>
              <g id="cinemaSwimmerMarker" class="cinema-swimmer" hidden><circle r="11"></circle><circle r="3"></circle><text x="17" y="4">泳者</text></g>
            </svg>
            <div id="cinemaSceneEmpty" class="cinema-scene-empty">等待板端有效相对位置</div>
            <span id="cinemaSceneRange" class="cinema-range">外圈 —</span>
          </div>
          <div class="cinema-scene-legend"><span><i class="cinema-legend-boat"></i>本船</span><span><i class="cinema-legend-swimmer"></i><span id="cinemaTargetLegend">目标</span></span><span><i class="cinema-legend-trail"></i><span id="cinemaTrailLegend">目标相对轨迹</span></span><span><i class="cinema-legend-aim"></i>云台指向</span></div>
          <dl class="cinema-scene-readings">
            <div><dt>目标距离</dt><dd id="cinematographyDistance">—</dd></div>
            <div><dt>目标相对船首</dt><dd id="cinemaRelativeBearing">—</dd></div>
            <div><dt>云台相对船首</dt><dd id="cinemaGimbalAngle">—</dd></div>
          </dl>
          <p id="cinemaSceneDescription" class="cinema-scene-description" role="status">显示板端计算的相对位置；轨迹不是地理航迹。</p>
        </section>
        <section class="cinema-operator" aria-label="自主运镜控制">
          <div class="cinema-section-heading"><div><h3>视觉识别</h3><p>云台画面构图，双目提供船体位置</p></div><span id="cinemaVisionSource" class="cinema-source">等待确认</span></div>
          <div class="cinema-target-choice" role="group" aria-label="视觉识别目标">
            <button type="button" data-cinema-target="swimmer" aria-pressed="true">泳者</button>
            <button type="button" data-cinema-target="swim_cap" aria-pressed="false">泳帽 <small id="cinemaCapPending" hidden>模型待接入</small></button>
            <button type="button" data-cinema-target="vessel" aria-pressed="false">船体 <small id="cinemaVesselPending">模型待配置</small></button>
          </div>
          <label class="cinema-vision" for="cinematographyVision">
            <span><strong>开启视觉识别</strong><small id="cinematographyVisionDetail">等待设备反馈</small></span>
            <input id="cinematographyVision" type="checkbox" role="switch" aria-label="开启视觉识别" aria-describedby="cinematographyVisionDetail" disabled>
          </label>
          <dl class="cinema-readings">
            <div><dt>船体定位</dt><dd id="cinemaPositionSource">等待设备反馈</dd></div>
            <div><dt>云台方式</dt><dd id="cinemaGimbalSource">等待设备反馈</dd></div>
            <div id="cinemaStereoTaskRow"><dt>双目任务</dt><dd id="cinemaStereoTask" role="status">等待设备反馈</dd></div>
            <div id="cinemaGimbalModelRow"><dt>云台模型</dt><dd id="cinemaGimbalModel" role="status">等待设备反馈</dd></div>
            <div><dt>当前目标</dt><dd id="cinematographyTarget">—</dd></div>
            <div><dt>策略意图</dt><dd id="cinematographyIntent">—</dd></div>
          </dl>
          <div class="cinema-commands">
            <label id="cinematographyModeLabel" hidden>运镜模式 <select id="cinematographyMode"></select></label>
            <div class="cinema-actions">
              <button type="button" class="experiment-secondary" data-cinema-action="start" disabled>启动运镜</button>
              <button type="button" class="experiment-secondary" data-cinema-action="stop" disabled>停止运镜</button>
            </div>
            <p id="cinematographyReason" class="experiment-status"></p>
            <p id="cinematographyActionStatus" role="status" class="experiment-status"></p>
          </div>
          <footer class="cinema-device">
            <button type="button" class="experiment-secondary" data-cinema-device>设备控制</button>
            <button type="button" class="experiment-secondary" data-cinema-disarm hidden>解除武装</button>
          </footer>
        </section>
      </div>`;
    const find = selector => panel.querySelector(selector);
    const status = find('#cinematographyStatus');
    const reason = find('#cinematographyReason');
    const mode = find('#cinematographyMode');
    const vision = find('#cinematographyVision');
    const actionStatus = find('#cinematographyActionStatus');
    const disarm = find('[data-cinema-disarm]');
    const actions = [...panel.querySelectorAll('[data-cinema-action]')];
    const targetButtons = [...panel.querySelectorAll('[data-cinema-target]')];
    const cameraMode = document.getElementById('cinemaCameraMode');
    let authority, data = unavailable, busy = false, pending, timer, generation = 0, subscriptions = [];
    const demo = { running: false, p_enabled: false, vision_target: 'swimmer' };

    function demoPosition(time) {
        return { north_m: 5.3 + Math.sin(time / 8) * 1.3, east_m: 2.8 + Math.cos(time / 10) * 1.8 };
    }
    function demoState() {
        const now = Date.now(), time = now / 1000, swimmer = demoPosition(time);
        const configured = demo.vision_target !== 'vessel';
        const waiting = demo.p_enabled && !configured;
        const heading = 22 + Math.sin(time / 13) * 8;
        const bearing = Math.atan2(swimmer.east_m, swimmer.north_m) * 180 / Math.PI;
        const yaw = (bearing - heading + 540) % 360 - 180;
        return normalizeCinematography({
            schema_version: 1, available: true, state: demo.running ? 'running' : 'idle', mode: 'relative_follow', modes: ['relative_follow'],
            reason: waiting ? '本地界面模拟 · 船体模型待配置，暂不可启动视觉运镜' : '本地界面模拟，未读取板端数据',
            can_start: !demo.running && !waiting, can_stop: demo.running, can_set_p: true,
            p_enabled: demo.p_enabled, vision_target: demo.vision_target,
            vision_targets: { swimmer: { available: true }, swim_cap: { available: true }, vessel: { available: false, reason: '船体模型待配置' } },
            perception_task: demo.p_enabled ? { target_type: demo.vision_target, state: waiting ? 'requested' : 'ready', ready: !waiting, position_ready: !waiting,
                loaded: waiting ? null : { target_type: demo.vision_target, model_id: 'interface_demo', state: 'ready' } } : null,
            gimbal_model: { target_type: demo.vision_target, configured, state: !configured ? 'unconfigured' : demo.running && demo.p_enabled ? 'ready' : 'idle',
                loaded_target: demo.running && demo.p_enabled && configured ? demo.vision_target : null },
            target_state: demo.running ? (demo.p_enabled ? 'detected' : 'uwb') : 'idle',
            intent_mode: demo.running ? 'RELATIVE_HOLD' : 'STOP', executed_mode: demo.running ? 'RELATIVE_HOLD' : 'STOP',
            gimbal_source: demo.p_enabled && demo.running ? 'yolo' : 'uwb',
            position_source: demo.p_enabled ? 'stereo' : 'uwb', gimbal_tracking_source: demo.p_enabled ? 'mono' : 'uwb',
            target_distance_m: Math.hypot(swimmer.north_m, swimmer.east_m),
            uwb_distance_m: Math.hypot(swimmer.north_m, swimmer.east_m),
            scene: { status: waiting ? 'unavailable' : 'live', source: 'interface_demo', frame: 'boat_origin_ne', sample_at_ms: now, age_ms: 0,
                boat: { north_m: 0, east_m: 0, heading_deg: heading }, swimmer: waiting ? null : swimmer,
                trail: waiting ? [] : Array.from({ length: 30 }, (_, index) => ({ ...demoPosition(time - 29 + index), at_ms: now - (29 - index) * 1000 })),
                gimbal: { valid: demo.running, yaw_relative_deg: demo.running ? yaw : null, pitch_deg: demo.running ? -7 : null, sample_at_ms: now, age_ms: 0 } }
        });
    }

    function renderScene(simulated) {
        const scene = data.scene;
        const plot = cinemaScenePlot(scene);
        const vesselFrame = scene?.frame === 'boat_origin_frd';
        const empty = find('#cinemaSceneEmpty');
        const swimmer = find('#cinemaSwimmerMarker');
        const aim = find('#cinemaAim');
        const trail = find('#cinemaTrail');
        const boat = find('#cinemaBoat');
        const targetName = data.p_enabled ? perceptionTargetName(data.vision_target) : '信标目标';
        find('#cinemaSceneOrientation').textContent = vesselFrame ? '以本船为中心，船首朝上' : '以本船为中心，北向朝上';
        find('#cinemaPlotUp').textContent = vesselFrame ? '船首' : '北';
        find('#cinemaPlotRight').textContent = vesselFrame ? '右舷' : '东';
        swimmer.querySelector('text').textContent = targetName;
        find('#cinemaTargetLegend').textContent = targetName;
        empty.hidden = Boolean(plot);
        empty.textContent = scene?.status === 'live' && scene?.swimmer ? '相对位置已过期，等待新采样' : '等待板端有效相对位置';
        swimmer.hidden = !plot;
        aim.hidden = !plot?.aim;
        trail.setAttribute('d', plot?.trail.length ? plot.trail.map((point, index) => `${index ? 'L' : 'M'}${point.x.toFixed(1)} ${point.y.toFixed(1)}`).join(' ') : '');
        boat.setAttribute('transform', `translate(180 132) rotate(${plot?.heading ?? 0})`);
        if (plot) swimmer.setAttribute('transform', `translate(${plot.swimmer.x.toFixed(1)} ${plot.swimmer.y.toFixed(1)})`);
        if (plot?.aim) { aim.setAttribute('x2', plot.aim.x.toFixed(1)); aim.setAttribute('y2', plot.aim.y.toFixed(1)); }
        find('#cinemaSceneRange').textContent = plot ? `外圈 ${plot.range_m} m` : '外圈 —';
        const positionLabel = data.position_source === 'stereo' ? '双目' : data.position_source === 'uwb' ? 'UWB' : null;
        find('#cinemaSceneSource').textContent = simulated ? '界面模拟' : plot ? `板端${positionLabel ? ' · ' + positionLabel : ''}` : '等待数据';
        find('#cinemaTrailLegend').textContent = `目标相对轨迹${positionLabel ? '（' + positionLabel + '）' : ''}`;
        const distance = plot?.distance_m ?? (data.position_source === 'uwb' ? data.uwb_distance_m : null);
        find('#cinematographyDistance').textContent = distance === null ? '—' : distance.toFixed(2) + ' m';
        const relativeBearing = plot ? scene.relative_bearing_deg
            ?? (plot.heading !== null ? (plot.bearing_deg - plot.heading + 540) % 360 - 180 : null) : null;
        find('#cinemaRelativeBearing').textContent = relativeBearing === null ? '—' : `${relativeBearing >= 0 ? '右' : '左'} ${Math.abs(relativeBearing).toFixed(0)}°`;
        const yaw = plot && scene.gimbal.valid ? scene.gimbal.yaw_relative_deg : null;
        find('#cinemaGimbalAngle').textContent = yaw === null ? '—' : `${yaw >= 0 ? '右' : '左'} ${Math.abs(yaw).toFixed(0)}°`;
        find('#cinemaSceneDescription').textContent = simulated ? '本地界面模拟。轨迹表示目标相对本船的位置变化。'
            : vesselFrame ? '航向暂不可用，显示信标相对船首的实测位置。'
            : plot ? '轨迹表示目标相对本船的位置变化。'
            : data.position_source === 'stereo' ? '等待双目有效深度与相对位置。' : '等待板端收到有效的 UWB 距离和方位。';
        find('#cinemaSceneSvg').setAttribute('aria-label', plot
            ? `${targetName}在本船${find('#cinemaRelativeBearing').textContent}，距离${find('#cinematographyDistance').textContent}；云台相对船首${find('#cinemaGimbalAngle').textContent}`
            : '本船与目标相对位置暂无有效数据');
    }

    function render() {
        const simulated = preview.state.transportMode === 'mock';
        const waiting = data.can_stop && ['stereo_unavailable', 'uwb_stale'].includes(data.reason);
        status.textContent = (simulated ? '演示 · ' : '') + (waiting ? '持续搜索 · 推进停止' : states[data.state] || '状态未知');
        status.dataset.state = data.state;
        reason.textContent = [blockers[data.reason] || data.reason, (!simulated && authority?.connected && !authority.canControl) ? '当前页面只读' : ''].filter(Boolean).join(' · ');
        vision.checked = data.p_enabled === true;
        const visualReady = data.vision_targets[data.vision_target]?.available === true;
        vision.disabled = busy || !canRequestCinematography(data, authority, 'vision');
        find('#cinematographyVisionDetail').textContent = data.p_enabled === false ? '关闭 · 船体和云台均使用 UWB'
            : data.p_enabled === null ? '等待设备反馈'
            : !visualReady ? data.vision_targets[data.vision_target]?.reason || '模型待接入'
            : '船体用双目定位，云台独立视觉跟踪';
        find('#cinemaVisionSource').textContent = data.p_enabled === null ? '等待确认' : data.p_enabled ? '已选视觉定位' : '已选 UWB';
        find('#cinemaPositionSource').textContent = data.position_source === 'stereo' ? '双目相对位置' : data.position_source === 'uwb' ? 'UWB 信标' : '等待设备反馈';
        find('#cinemaGimbalSource').textContent = data.gimbal_tracking_source === 'mono' ? '独立视觉' : data.gimbal_tracking_source === 'uwb' ? 'UWB 信标' : '等待设备反馈';
        find('#cinemaCapPending').hidden = data.vision_targets.swim_cap.available;
        find('#cinemaVesselPending').hidden = data.vision_targets.vessel.available;
        for (const [id, value] of [['cinemaStereoTask', stereoTaskStatus(data.perception_task, data.vision_target)], ['cinemaGimbalModel', gimbalModelStatus(data.gimbal_model, data.vision_target)]]) {
            find('#' + id + 'Row').hidden = data.p_enabled !== true;
            find('#' + id).textContent = value.text;
            find('#' + id).dataset.phase = value.phase;
        }
        for (const button of targetButtons) {
            const target = button.dataset.cinemaTarget;
            const active = data.vision_target === target;
            button.classList.toggle('active', active);
            button.setAttribute('aria-pressed', String(active));
            button.disabled = busy || !canRequestCinematography(data, authority, 'vision');
            button.title = data.vision_targets[target]?.reason || '';
            if (button.title) button.setAttribute('aria-description', button.title);
            else button.removeAttribute('aria-description');
        }
        find('#cinematographyTarget').textContent = cinematographyTargetLabel(data);
        find('#cinematographyIntent').textContent = data.intent_mode === 'WORLD_HOLD' && data.executed_mode === 'STOP'
            ? '原地停机（策略请求原地保持）' : intents[data.intent_mode] || '—';
        if (cameraMode) cameraMode.textContent = waiting ? '运镜搜索中 · 推进停止' : data.state !== 'running' ? '运镜待机 · 云台未接管'
            : data.p_enabled ? `云台独立视觉：${perceptionTargetName(data.vision_target)}` : '视觉关闭 · UWB 指向';
        renderScene(simulated);
        const signature = JSON.stringify(data.modes);
        if (mode.dataset.signature !== signature) {
            mode.dataset.signature = signature;
            const previous = mode.value;
            mode.replaceChildren(...data.modes.map(name => new Option(name, name)));
            if (data.modes.includes(previous)) mode.value = previous;
            else if (data.modes.includes(data.mode)) mode.value = data.mode;
        }
        find('#cinematographyModeLabel').hidden = data.modes.length <= 1;
        mode.disabled = busy || !canRequestCinematography(data, authority, 'start');
        for (const button of actions) button.disabled = busy || !canRequestCinematography(data, authority, button.dataset.cinemaAction);
        disarm.hidden = !preview.state.armed;
        disarm.disabled = !authority?.canControl || !authority.connected || preview.state.disarmPending;
    }

    async function refresh() {
        if (panel.hidden || pending || busy) return;
        if (!authority?.connected) {
            data = { ...unavailable, reason: '请连接并配对设备。' };
            render();
            return;
        }
        if (preview.state.transportMode === 'mock') { data = demoState(); render(); return; }
        const token = new AbortController();
        pending = token;
        const deadline = setTimeout(() => token.abort(), 3500);
        try {
            const response = await request(endpoint + '/state', { cache: 'no-store', signal: token.signal });
            const wire = await response.json().catch(() => ({}));
            if (pending !== token || panel.hidden) return;
            if (!response.ok || wire.success !== true) throw new Error(wire.message || '暂时无法读取自主运镜状态');
            data = normalizeCinematography(wire.data);
        } catch (error) {
            if (pending !== token || panel.hidden) return;
            data = { ...unavailable, reason: error.name === 'AbortError' ? '读取自主运镜状态超时' : error.message };
        } finally {
            clearTimeout(deadline);
            if (pending === token) { pending = null; render(); }
        }
    }

    async function command(name, parameters) {
        if (busy || !canRequestCinematography(data, authority, name)) { render(); return; }
        const version = generation;
        busy = true;
        pending?.abort();
        pending = null;
        actionStatus.textContent = '正在等待板端确认…';
        render();
        try {
            if (authority.mode === 'mock') {
                if (name === 'start') demo.running = true;
                if (name === 'stop') demo.running = false;
                if (name === 'vision') {
                    demo.p_enabled = parameters.p_enabled === true;
                    demo.vision_target = Object.hasOwn(targetNames, parameters.vision_target) ? parameters.vision_target : 'swimmer';
                    if (demo.p_enabled && demo.vision_target === 'vessel') demo.running = false;
                }
                data = demoState();
                actionStatus.textContent = '仅更新本地界面模拟';
                return;
            }
            const response = await request(endpoint + '/' + name, {
                method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(parameters)
            });
            const wire = await response.json().catch(() => ({}));
            if (version !== generation) return;
            if (!response.ok || wire.success !== true) throw new Error(wire.message || '操作未完成');
            data = normalizeCinematography(wire.data);
            actionStatus.textContent = '';
        } catch (error) {
            if (version === generation) actionStatus.textContent = error.message;
        } finally {
            if (version === generation) { busy = false; render(); refresh(); }
        }
    }

    vision.addEventListener('change', () => command('vision', { p_enabled: vision.checked, vision_target: data.vision_target }));
    for (const button of targetButtons) button.addEventListener('click', () => {
        const target = button.dataset.cinemaTarget;
        if (target !== data.vision_target)
            command('vision', { p_enabled: data.p_enabled === true, vision_target: target });
    });
    for (const button of actions) button.addEventListener('click', () => command(button.dataset.cinemaAction,
        button.dataset.cinemaAction === 'start' && data.modes.includes(mode.value) ? { mode: mode.value } : {}));
    find('[data-cinema-device]').addEventListener('click', () => preview.showView('device'));
    disarm.addEventListener('click', () => {
        if (!disarm.disabled && authority?.canControl && preview.state.armed) document.getElementById('disarmButton').click();
    });
    function close() {
        generation++;
        clearInterval(timer);
        for (const unsubscribe of subscriptions) unsubscribe();
        subscriptions = [];
        pending?.abort();
        pending = null;
        busy = false;
    }
    function open() {
        close();
        authority = preview.getTransport();
        data = { ...unavailable, reason: '正在获取板端状态…' };
        actionStatus.textContent = '';
        render();
        if (authority) subscriptions = [
            authority.on('controlSession', render),
            authority.on('connection', () => { pending?.abort(); pending = null; refresh(); })
        ];
        find('h2').focus({ preventScroll: true });
        refresh();
        timer = setInterval(refresh, 1000);
    }
    document.addEventListener('manta:cinematography-view', event => event.detail ? open() : close());
    document.addEventListener('click', event => {
        const button = event.target.closest?.('[data-cinematography-open]');
        if (!button || !preview.state.connected) return;
        button.closest('dialog')?.close();
        preview.showView('cinematography');
    });
    window.addEventListener('pagehide', close);
    window.addEventListener('pageshow', event => { if (event.persisted && !panel.hidden) open(); });
    // The navigation event may precede loading this module on a slow connection.
    if (!panel.hidden) open();
}

if (typeof window !== 'undefined' && window.MantaPreview && window.MantaAppTransport) {
    mount(window.MantaPreview, window.MantaAppTransport.request);
}
