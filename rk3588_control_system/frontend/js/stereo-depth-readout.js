const template = document.querySelector('#stereoDepthTemplate');
const readouts = Array.from(document.querySelectorAll('[data-stereo-depth]'), host => {
    host.append(template.content.cloneNode(true));
    host.querySelector('[data-depth-rate-label]').hidden = host.dataset.stereoDepth !== 'console';
    return {
        host,
        reference: host.querySelector('[data-depth-reference]'),
        status: host.querySelector('[data-depth-status]'),
        distance: host.querySelector('[data-depth-distance]'),
        bearing: host.querySelector('[data-depth-bearing]'),
        rate: host.querySelector('[data-depth-rate]'),
    };
});

const requestTimeoutMs = 3200;
const request = (...args) => (globalThis.MantaAppTransport?.request || globalThis.fetch)(...args);
const visible = host => !document.hidden && host.getClientRects().length > 0;
const relativePositionPanel = document.querySelector('#relativePositionPanel');
const targetNames = Object.freeze({vessel:'船体', swimmer:'泳者', swim_cap:'泳帽', face:'人脸'});
const isConsole = view => view.host.dataset.stereoDepth === 'console';
// Keep the existing follow/position consumer separate from the display points.
const needsDepth = view => visible(view.host) || (isConsole(view) &&
    ((relativePositionPanel && visible(relativePositionPanel)) || visible(document.querySelector('#driveFollowControl'))));

let vesselReading = null;
const notifyVesselPosition = () => window.dispatchEvent(new Event('manta-stereo-position-change'));

window.MantaStereoPosition = {
    read() {
        if ((vesselReading?.result || vesselReading?.last) && performance.now() >= vesselReading.expiresAt) {
            return { result: null, last: null, status: vesselReading.last ? vesselReading.status : '双目观测已过期' };
        }
        return vesselReading;
    },
};
const setText = (element, value) => { if (element.textContent !== value) element.textContent = value; };

// Each endpoint has its own request and retry schedule.
function pollWhenVisible(isNeeded, poll, nextDelay) {
    let running = false;
    let timer;
    let inFlight;

    function pause() {
        running = false;
        clearTimeout(timer);
        inFlight?.abort();
        inFlight = undefined;
    }

    function resume() {
        if (running || document.hidden) return;
        running = true;
        void run();
    }

    async function run() {
        if (!running) return;
        if (!isNeeded()) {
            timer = setTimeout(run, 500);
            return;
        }
        const started = performance.now();
        const controller = new AbortController();
        inFlight = controller;
        const signal = AbortSignal.any([controller.signal, AbortSignal.timeout(requestTimeoutMs)]);
        try {
            await poll(signal, controller.signal, started);
        } finally {
            if (inFlight === controller) {
                inFlight = undefined;
                if (running) timer = setTimeout(run, nextDelay(performance.now() - started));
            }
        }
    }

    document.addEventListener('visibilitychange', () => document.hidden ? pause() : resume());
    window.addEventListener('pagehide', pause);
    window.addEventListener('pageshow', resume);
    resume();
}

function direction(value, unit) {
    if (!Number.isFinite(value)) return `—${unit}`;
    const magnitude = Math.abs(value).toFixed(1);
    return `${magnitude === '0.0' ? '' : value < 0 ? '左 ' : '右 '}${magnitude}${unit}`;
}

function render(view, sample, status, reference, vessel = false, grace = null, held = null) {
    setText(view.reference, reference);
    setText(view.status, held ? `上次实测 · ${status}` : status);
    const display = sample ?? held;
    setText(view.distance, display ? `${display.distance.toFixed(2)} m` : '— m');
    setText(view.bearing, direction(display?.bearing, '°'));
    view.distance.style.opacity = view.bearing.style.opacity = held ? '0.8' : '';
    setText(view.rate, direction(sample?.rate, ' °/s'));
    if (sample) view.host.dataset.depthSequence = sample.sequence;
    else delete view.host.dataset.depthSequence;
    if (isConsole(view)) {
        // The existing vessel position consumer must never receive another target.
        const reading = vessel && view.targetType === 'vessel' ? {
            status,
            result: sample?.position ?? null,
            last: grace?.point ?? null,
            expiresAt: sample?.expiresAt ?? grace?.expiresAt ?? 0,
        } : null;
        const changed = reading?.result || vesselReading?.result || reading?.status !== vesselReading?.status
            || reading?.last !== vesselReading?.last;
        vesselReading = reading;
        if (changed) notifyVesselPosition();
    }
}

function clearVesselDisplay(view) {
    view.vesselHistory = [];
    view.lastDisplayReading = null;
}

function bearingTrend(history, time) {
    if (history.length < 3 || time - history[0].time < 400) return null;
    const points = history.map(item => [(item.time - time) / 1000, item.unwrappedBearing]);
    const meanTime = points.reduce((sum, [seconds]) => sum + seconds, 0) / points.length;
    const meanBearing = points.reduce((sum, [, bearing]) => sum + bearing, 0) / points.length;
    let covariance = 0;
    let variance = 0;
    for (const [seconds, bearing] of points) {
        const offset = seconds - meanTime;
        covariance += offset * (bearing - meanBearing);
        variance += offset ** 2;
    }
    return covariance / variance;
}

function smoothVesselDisplay(view, time, distance, bearing, expiresAt) {
    const previous = view.vesselHistory.at(-1);
    const elapsed = time - previous?.time;
    if (!(elapsed > 0 && elapsed <= 500)) clearVesselDisplay(view);
    const anchor = view.vesselHistory.at(-1);
    const unwrappedBearing = anchor
        ? anchor.unwrappedBearing + ((bearing - anchor.bearing + 540) % 360 - 180)
        : bearing;
    const history = view.vesselHistory.filter(item => time - item.time <= 820);
    history.push({ time, distance, bearing, unwrappedBearing });
    const distances = history.slice(-3).map(item => item.distance).sort((a, b) => a - b);
    const middle = Math.floor(distances.length / 2);
    const median = (distances[middle] + distances[Math.floor((distances.length - 1) / 2)]) / 2;
    const last = view.lastDisplayReading;
    const smoothed = last ? last.distance + (1 - Math.exp(-elapsed / 200)) * (median - last.distance) : median;
    const reading = { distance: smoothed, bearing, rate: bearingTrend(history, time), expiresAt };
    view.vesselHistory = history;
    view.lastDisplayReading = reading;
    return reading;
}

function showDepth(view, data, networkMs) {
    const task = data?.task;
    const type = task?.target_type;
    const targetMode = isConsole(view) && Object.hasOwn(targetNames, type);
    const label = targetNames[type];
    view.targetType = targetMode ? type : null;
    const reference = targetMode ? `${label}目标 · 船体坐标` : '中心测距 · 右侧镜头';
    const loaded = task?.loaded;
    const canMeasure = loaded?.state == null || loaded.state === 'ready';
    const sample = targetMode
        ? canMeasure && data.observations?.find(item => item.source === 'stereo' && item.target_type === type
            && item.task_request_id === task.request_id && item.task_generation === task.generation
            && typeof loaded?.stream_epoch === 'string' && item.stream_epoch === loaded.stream_epoch
            && item.sensor_id === loaded.sensor_id)
        : data?.depth_probe;
    const track = targetMode ? JSON.stringify([type, task.request_id, task.generation, loaded?.sensor_id, loaded?.stream_epoch]) : undefined;
    const sameTrack = track === view.targetTrack;
    if (!sameTrack) {
        view.targetTrack = track;
        view.targetSequence = undefined;
        view.measurementId = null;
        clearVesselDisplay(view);
    }
    if (targetMode && sample) {
        // An older or repeated packet cannot replace the display or rearm its expiry.
        if (!Number.isSafeInteger(sample.sequence) || sample.sequence <= (view.targetSequence ?? -1)) return;
        view.targetSequence = sample.sequence;
        if (sample.status === 'detected' && view.measurementId !== (sample.track_id ?? null)) {
            view.measurementId = sample.track_id ?? null;
            clearVesselDisplay(view);
        }
    }
    const age = Number.isFinite(sample?.age_ms) && sample.age_ms >= 0 ? sample.age_ms : Infinity;
    const remaining = data?.max_age_ms - age - networkMs;
    const position = sample?.position;
    const validTarget = sample?.status === 'detected' && sample.depth_valid === true
        && position?.valid === true && position.frame === 'body_frd'
        && Number.isFinite(sample.captured_at_ms)
        && Number.isFinite(position.forward_m) && Number.isFinite(position.right_m);
    clearTimeout(view.expiry);
    if (!(remaining > 0) || (targetMode ? !validTarget : sample?.frame !== 'camera_optical_rdf')) {
        let message = '等待双目数据';
        if (targetMode) {
            if (task.state === 'error' || loaded?.state === 'error') message = `${label}模型不可用`;
            else if (task.state === 'loading' || loaded?.state === 'loading') message = `正在加载${label}模型`;
            else if (!(remaining > 0)) message = sample || data.task.reason === 'observation_expired' ? '双目观测已过期' : '等待双目观测';
            else if (sample.selection_reason === 'ambiguous') message = `${label}匹配不确定`;
            else message = sample.status === 'detected' ? `已识别${label}，深度无效` : `未检测到${label}`;
        }
        const previous = sameTrack && type === 'vessel' ? vesselReading?.result : null;
        const now = performance.now();
        const last = view.lastDisplayReading;
        const held = targetMode && canMeasure && sameTrack && remaining > 0 && sample?.selection_reason !== 'ambiguous'
            && last?.expiresAt > now ? last : null;
        let grace = null;
        if (targetMode && sameTrack && remaining > 0 && sample.status === 'no_target'
            && sample.selection_reason !== 'ambiguous' && previous?.sequence === sample.sequence - 1
            && vesselReading.expiresAt > now) {
            // Only the immediately following missed frame may display this point.
            // Keep the original capture deadline and exclude live validity.
            const { xM, yM, distanceM, bearingDeg } = previous;
            const expiresAt = Math.min(vesselReading.expiresAt, now + remaining);
            grace = { point: { xM, yM, distanceM, bearingDeg }, expiresAt };
        }
        function renderMissing() {
            const now = performance.now();
            const visibleHold = held?.expiresAt > now ? held : null;
            const visibleGrace = grace?.expiresAt > now ? grace : null;
            if (!visibleHold) clearVesselDisplay(view);
            render(view, null, message, reference, targetMode, visibleGrace, visibleHold);
            const deadline = Math.min(visibleHold?.expiresAt ?? Infinity, visibleGrace?.expiresAt ?? Infinity);
            if (Number.isFinite(deadline)) view.expiry = setTimeout(renderMissing, Math.ceil(deadline - now));
        }
        renderMissing();
        return;
    }
    const distance = targetMode ? Math.hypot(position.forward_m, position.right_m) : sample.distance_m;
    const bearing = targetMode ? Math.atan2(position.right_m, position.forward_m) * 180 / Math.PI : -sample.bearing_deg;
    if (!Number.isFinite(distance) || !Number.isFinite(bearing)) {
        render(view, null, '当前无有效深度', reference, targetMode);
        return;
    }
    const expiresAt = performance.now() + remaining;
    const holdExpiresAt = expiresAt - Math.max(0, data.max_age_ms - 500);
    const display = targetMode ? smoothVesselDisplay(view, sample.captured_at_ms, distance, bearing, holdExpiresAt)
        : { distance, bearing, rate: null };
    const targetPosition = targetMode ? {
        source: 'stereo', valid: true, frameId: sample.frame_id, sequence: sample.sequence,
        xM: position.forward_m, yM: -position.right_m, distanceM: distance, bearingDeg: -bearing,
        measurementUpdatedAt: sample.captured_at_ms,
    } : null;
    render(view, { ...display, sequence: sample.sequence, position: targetPosition, expiresAt },
        '实时', reference, targetMode);
    view.expiry = setTimeout(() => {
        if (targetMode) clearVesselDisplay(view);
        render(view, null, targetMode ? '双目观测已过期' : '等待双目数据', reference, targetMode);
    }, Math.max(0, expiresAt - performance.now()));
}

let depthFailures=0;
async function pollDepth(signal, stopped, started) {
    try {
        const response = await request('/api/perception/state', { cache: 'no-store', signal });
        if (!response.ok) throw new Error(`HTTP ${response.status}`);
        const { data } = await response.json();
        signal.throwIfAborted();
        depthFailures=0;
        const networkMs = performance.now() - started;
        for (const view of readouts) {
            if (needsDepth(view)) showDepth(view, data, networkMs);
        }
    } catch {
        if (stopped.aborted || ++depthFailures<2) return;
        for (const view of readouts) {
            if (needsDepth(view)) {
                clearTimeout(view.expiry);
                clearVesselDisplay(view);
                render(view, null, '感知连接中断，正在重试', '双目视觉', Boolean(view.targetTrack));
            }
        }
    }
}

const panel=document.querySelector('#stereoPoints');
if(panel) {
    const screen=document.querySelector('#controlScreen');
    const shell=document.querySelector('#appShell');
    const status=panel.querySelector('.point-link');
    const lines=[...panel.querySelectorAll('tbody tr')].map((row,index)=>({
        row, cells:row.querySelectorAll('td'),
        dot:panel.querySelector('.point-symbol[data-slot="'+index+'"]')
    }));
    let epoch=0, failures=0;
    function renderPoint(line,point,ttl) {
        clearTimeout(line.expiry);
        const ok=point && Number.isFinite(point.x) && Number.isFinite(point.y)
            && Math.hypot(point.x,point.y)<=5.4 && ttl>0;
        line.dot.setAttribute('visibility',ok?'visible':'hidden');
        line.row.dataset.valid=ok?'yes':'no';
        if (!ok) {
            line.dot.removeAttribute('transform');
            for(const cell of line.cells)setText(cell,'—');
            return;
        }
        // Metres already in bow axes. Only change the plotting scale and screen direction.
        line.dot.setAttribute('transform','translate('+(48*point.x)+' '+(-48*point.y)+')');
        for(const [i,value] of [point.x,point.y].entries()){
            setText(line.cells[i],(Math.abs(value)<.005?0:value).toFixed(2));
        }
        line.expiry=setTimeout(()=>{renderPoint(line,null);summary()},Math.ceil(ttl));
    }
    function summary() {
        const count=lines.filter(line=>line.row.dataset.valid==='yes').length;
        status.dataset.state=count?'online':'waiting';
        setText(status,count?count+' 路有效':'暂无有效坐标');
    }
    function clear(message) {
        for(const line of lines)renderPoint(line,null);
        status.dataset.state='offline';
        setText(status,message);
    }
    const needed=()=>!screen.hidden && shell.dataset.workspace!=='cinematography' && visible(panel);
    const toggle = document.querySelector('#manualStereoPoints');
    let lease = null, renewal, busy = false, mode = 'off', known = false;
    function canUse() {
        const bridge = window.MantaPreview;
        const link = bridge?.getTransport?.();
        return bridge?.state.transportMode === 'live' && link?.connected && link.canControl;
    }
    function paintSwitch() {
        const automatic = mode === 'auto';
        const other = mode === 'manual' && !lease;
        toggle.disabled = busy || !known || automatic || other || !canUse();
        toggle.setAttribute('aria-checked', String(Boolean(lease)));
        toggle.querySelector('span').textContent = automatic ? '任务使用中' : other ? '查看中' : '临时查看';
        toggle.title = automatic ? '双目由跟随或运镜任务控制' : !canUse() ? '获取控制权后可临时查看'
            : '查看船体坐标，不改变跟随定位源。离开页面后自动关闭。';
    }
    async function send(action, id) {
        const response = await request('/api/stereo/points/manual', {
            method:'POST', headers:{'Content-Type':'application/json'}, body: JSON.stringify({action, id}),
            keepalive: action === 'stop', signal: AbortSignal.timeout(2500)
        });
        const data = await response.json();
        if (!response.ok || data.success !== true) throw Error(data.message || '临时查看失败');
        return data;
    }
    function release(message) {
        const id = lease;
        lease = null;
        busy = false;
        clearTimeout(renewal);
        epoch++;
        if (mode === 'manual') mode = 'off';
        paintSwitch();
        clear(message);
        if (id) void send('stop', id).catch(() => {}); // Server expiry covers a lost release.
    }
    async function activate(id, action) {
        try {
            const state = await send(action,id);
            if (lease !== id) {
                if (action === 'start') void send('stop', id).catch(() => {});
                return;
            }
            if (!needed() || !canUse() || state.mode !== 'manual') return release('临时查看已结束');
            mode = state.mode;
            busy = false;
            paintSwitch();
            renewal = setTimeout(() => {
                if (lease !== id) return;
                if (!needed() || !canUse()) return release('临时查看已结束');
                void activate(id, 'renew');
            }, 1250);
        } catch {
            if (lease === id) release('临时查看已结束');
        }
    }
    toggle.addEventListener('click', () => {
        if (toggle.disabled) return;
        if (lease) return release('双目已关闭');
        if (!canUse() || !needed()) return;
        epoch++;
        busy = true;
        lease = Array.from(crypto.getRandomValues(new Uint8Array(16)), n => n.toString(16).padStart(2,'0')).join('');
        paintSwitch();
        clear('正在开启');
        void activate(lease,'start');
    });
    function reset(){
        known = false;
        release('等待连接');
    }
    async function pollPoints(signal,stopped,started) {
        if (lease && !canUse()) release('临时查看已结束');
        if (busy) return;
        const token=epoch;
        try {
            const response=await request('/api/stereo/points',{cache:'no-store',signal});
            if(signal.aborted || !needed() || token!==epoch)return;
            if(response.status!==200) {
                known = false;
                release([401,403].includes(response.status)?'等待连接':'等待坐标');
                failures++;
                return;
            }
            const {points,age_ms,mode:nextMode,target,enabled}=await response.json();
            signal.throwIfAborted();
            if(!needed() || token!==epoch)return;
            if(!Array.isArray(points)||!Array.isArray(age_ms)||points.length!==3||age_ms.length!==3)throw Error();
            mode = nextMode;
            known = ['manual','auto','off'].includes(mode);
            if (mode !== 'manual' && lease) release('临时查看已结束');
            paintSwitch();
            failures=0;
            if (enabled === false) {
                clear(mode === 'auto' ? '正在识别' + (targetNames[target] || '目标') : '双目已关闭');
                return;
            }
            const transit=performance.now()-started;
            for(const [i,line] of lines.entries()){
                const age=age_ms[i];
                renderPoint(line,points[i],Number.isFinite(age)&&age>=0?1000-age-transit:0);
            }
            failures=0;
            if(age_ms.every(age=>age===null))clear('等待坐标');
            else summary();
        } catch {
            if(!stopped.aborted && token===epoch){
                failures++;
                known = false;
                paintSwitch();
                clear('正在重连');
            }
        }
    }
    document.addEventListener('visibilitychange',reset);
    window.addEventListener('pagehide',reset);
    new MutationObserver(()=>{if(screen.hidden)reset()})
        .observe(screen,{attributes:true,attributeFilter:['hidden']});
    new MutationObserver(()=>{if(shell.dataset.workspace==='cinematography')reset()})
        .observe(shell,{attributes:true,attributeFilter:['data-workspace']});
    pollWhenVisible(needed,pollPoints,elapsed=>failures?Math.min(1500,225*failures):mode==='off'?650:Math.max(30,160-elapsed));
}

if (readouts.length) {
    pollWhenVisible(() => readouts.some(needsDepth), pollDepth, elapsed => depthFailures ? Math.min(1500,200*depthFailures) : Math.max(65, 165 - elapsed));
}

