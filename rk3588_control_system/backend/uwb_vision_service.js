import fs from 'node:fs';
import { PureStereoVessel } from './pure_stereo_vessel.js';
import { logFusion } from './vision_fusion_log.js';
import { VesselTracker, vesselFeed } from './vessel_tracker.js';
import path from 'node:path';
import { FUSION_DEFAULTS, validateFusionConfig } from '../frontend/js/uwb-vision-core.js';
import { stereoDiagnostics } from './relative_position_control.js';
import { evaluateUwbStereo } from './uwb_stereo_fusion.js';
import { PERCEPTION_TARGETS } from './perception_service.js';

export function installUwbVisionApi(app, { filename, getInputs, getStereo = () => null, model = '', defaults = {},
    clock = Date.now, getTaskState = null, feed = vesselFeed(), threeCameraVessel = false, getTargetCapabilities = () => ({}),
    followInProgress = () => false, onFollowSourceChange = () => {} }) {
    let config = { ...FUSION_DEFAULTS, ...validateFusionConfig(defaults) }, enabled = false;
    if (fs.existsSync(filename)) {
        try { config = { ...config, ...validateFusionConfig(JSON.parse(fs.readFileSync(filename, 'utf8'))) }; }
        catch (error) { console.error('[UWB Vision] Invalid saved config; using uncalibrated defaults:', error.message); }
    }
    let followSource = 'uwb', visionTarget = 'swimmer';
    const tracker = new VesselTracker(), rig = new PureStereoVessel();
    const pureVessel = () => threeCameraVessel && typeof getTaskState === 'function' && followSource === 'stereo' && visionTarget === 'vessel';
    // Standalone services without task ownership use their single calibrated channel.
    const tracking = () => typeof getTaskState === 'function' && followSource === 'uwb+vision' && visionTarget === 'vessel' && enabled;
    let timer;
    function selectSource(source, target = visionTarget) {
        if (source !== followSource || target !== visionTarget) onFollowSourceChange(source, target);
        if (source !== followSource || target !== visionTarget) {
            tracker.reset();
            rig.reset();
            feed.stop();
            clearInterval(timer);
            timer = null;
        }
        followSource = source;
        visionTarget = target;
        enabled = source === 'uwb+vision';
        if ((tracking() || pureVessel()) && !timer) {
            timer = setInterval(() => {
                if (!tracking() && !pureVessel()) return;
                const task = getTaskState();
                if (!task?.owners?.includes('follow')) { tracker.reset(); rig.reset(); feed.stop(); return; }
                evaluate(clock(), true, task);
            }, 50);
            timer.unref();
        }
    }
    const evaluate = (now, advance = false, task = null) => {
        if (pureVessel()) {
            const active = task ?? getTaskState();
            if (!advance) return rig.read(active,now);
            return rig.step(active,getStereo('vessel',now),feed(now,active),now);
        }
        if (followSource === 'stereo') return stereoDiagnostics(getStereo(visionTarget, now), now);
        const input = { ...getInputs(now, visionTarget), enabled, config, now };
        if (!tracking()) {
            const out = evaluateUwbStereo(input);
            if (advance) logFusion(input, out, 'guidance');
            return out;
        }
        input.task = task ?? getTaskState();
        input.feed = feed(now, input.task);
        if (!advance) return tracker.preview(input);
        const out = tracker.step(input);
        logFusion(input, out, task ? 'timer' : 'guidance');
        return out;
    };
    const read = () => {
        const state = evaluate(clock());
        const perception_task = getTaskState?.() ?? null, vision_targets = getTargetCapabilities() || {};
        const capability = vision_targets[visionTarget];
        const unavailable = capability?.configured === false || capability?.available === false;
        const taskFailed = perception_task?.desired_target === visionTarget && perception_task?.state === 'error';
        let blocker = null;
        if (followSource !== 'uwb') {
            if (unavailable) blocker = capability.reason || '双目模型未配置';
            else if (taskFailed) blocker = perception_task.reason || '双目模型启动失败';
            else if (followSource === 'stereo' && !(perception_task?.target_type === visionTarget
                && (state.stereoRig || perception_task.position_ready) && state.result?.valid)) {
                if (perception_task?.loaded_target !== visionTarget) blocker = '等待双目模型加载';
                else if (state.stereoRig?.reason==='calibration_missing') blocker='双目安装标定不可用';
                else if (state.stereoRig?.reason==='need_pair') blocker='等待至少两路有效测距';
                else if (state.stereoRig) blocker = state.stereoRig.reason === 'conflict'
                    ? '多路船体位置不一致，等待确认' : '等待三路双目有效船体位置';
                else if (!state.observation) blocker = perception_task.reason === 'observation_expired' ? '双目观测已过期' : '等待首帧双目观测';
                else if (state.observation.selection_reason === 'ambiguous') blocker = '检测到多个候选，等待单一目标';
                else if (state.observation.status === 'no_target') blocker = '未检测到目标';
                else blocker = '已识别目标，等待有效深度';
            }
        }
        return { success: true, model: state.vision?.modelId || model, followSource, visionTarget, config: { ...config }, state,
            perception_task, vision_targets, can_start: blocker === null, start_blocker: blocker };
    };
    app.post('/api/uwb-vision/follow-source', (req, res) => {
        const source = req.body?.source;
        const target = req.body?.vision_target ?? visionTarget;
        if (!['uwb', 'uwb+vision', 'stereo'].includes(source) || !PERCEPTION_TARGETS.includes(target)
            || (source === 'uwb+vision' && target === 'face'))
            return res.status(400).json({ success: false, message: '跟随定位源无效' });
        if ((source !== followSource || target !== visionTarget) && followInProgress())
            return res.status(409).json({ success: false, code: 'FOLLOW_ACTIVE', message: '请停止船体跟随后再切换定位源' });
        try { selectSource(source, target); }
        catch (error) { return res.status(error.statusCode || 409).json({ success: false, code: error.code, message: error.message }); }
        return res.json(read());
    });
    app.get('/api/uwb-vision/state', (_req, res) => res.json(read()));
    // Mounted after the existing device pairing/owner middleware. No new auth bypass.
    app.post('/api/uwb-vision/config', (req, res) => {
        let next;
        try { next = { ...config, ...validateFusionConfig(req.body) }; }
        catch (error) { return res.status(400).json({ success: false, message: error.message }); }
        // Changing camera geometry invalidates the previous calibration unless explicitly reconfirmed.
        const geometryChanged = ['horizontalFovDeg', 'yawSign', 'imageSign', 'yawOffsetDeg'].some(key => next[key] !== config[key]);
        if (geometryChanged && req.body.calibrated !== true) next.calibrated = false;
        try {
            fs.mkdirSync(path.dirname(filename), { recursive: true });
            fs.writeFileSync(filename + '.tmp', JSON.stringify(next, null, 2) + '\n', { mode: 0o600 });
            fs.renameSync(filename + '.tmp', filename);
        } catch (error) {
            console.error('[UWB Vision] Config save failed:', error.message);
            return res.status(500).json({ success: false, message: '融合配置保存失败' });
        }
        tracker.reset();
        config = next;
        return res.json(read());
    });
    app.post('/api/uwb-vision/enabled', (req, res) => {
        if (typeof req.body?.enabled !== 'boolean') return res.status(400).json({ success: false, message: 'enabled 必须为布尔值' });
        if (!req.body.enabled && followSource === 'uwb+vision')
            return res.status(409).json({ success: false, message: '请先将自主跟随切换到纯 UWB' });
        enabled = req.body.enabled;
        return res.json(read());
    });
    // 仅跟随入口选择三路。纯双目丢点必须返回空值，禁止退回未转换的 01 观测。
    const followPerception = { latest(source,target,now) {
        if (source !== 'stereo' || target !== visionTarget || followSource !== 'stereo') return null;
        return pureVessel() ? evaluate(now,true).observation : getStereo(target,now);
    } };
    return { read, followPerception,
        rigDisplay: () => {
            const task = pureVessel() && getTaskState();
            return task?.owners?.includes('follow') ? rig.read(task,clock()).stereoRig.display : null;
        },
        get followSource() { return followSource; }, get visionTarget() { return visionTarget; }, guidance: now => followSource === 'uwb+vision' ? evaluate(now, true) : null,
        stop: () => selectSource('uwb') };
}
