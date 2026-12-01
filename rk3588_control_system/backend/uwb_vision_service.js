import fs from 'node:fs';
import path from 'node:path';
import { FUSION_DEFAULTS, validateFusionConfig } from '../frontend/js/uwb-vision-core.js';
import { stereoDiagnostics } from './relative_position_control.js';
import { evaluateUwbStereo } from './uwb_stereo_fusion.js';

export function installUwbVisionApi(app, { filename, getInputs, getStereo = () => null, model = '', defaults = {}, followInProgress = () => false, onFollowSourceChange = () => {} }) {
    let config = { ...FUSION_DEFAULTS, ...validateFusionConfig(defaults) }, enabled = false;
    if (fs.existsSync(filename)) {
        try { config = { ...config, ...validateFusionConfig(JSON.parse(fs.readFileSync(filename, 'utf8'))) }; }
        catch (error) { console.error('[UWB Vision] Invalid saved config; using uncalibrated defaults:', error.message); }
    }
    let followSource = 'uwb', visionTarget = 'swimmer';
    function selectSource(source, target = visionTarget) {
        if (source !== followSource || target !== visionTarget) onFollowSourceChange(source, target);
        followSource = source;
        visionTarget = target;
        enabled = source === 'uwb+vision';
    }
    const evaluate = now => followSource === 'stereo' ? stereoDiagnostics(getStereo(visionTarget, now), now)
        : evaluateUwbStereo({ ...getInputs(now, visionTarget), enabled, config, now });
    const read = () => {
        const state = evaluate(Date.now());
        return { success: true, model: state.vision?.modelId || model, followSource, visionTarget, config: { ...config }, state };
    };
    app.post('/api/uwb-vision/follow-source', (req, res) => {
        const source = req.body?.source;
        const target = req.body?.vision_target ?? visionTarget;
        if (!['uwb', 'uwb+vision', 'stereo'].includes(source) || !['swimmer', 'swim_cap'].includes(target))
            return res.status(400).json({ success: false, message: '跟随定位源无效' });
        if ((source !== followSource || target !== visionTarget) && followInProgress())
            return res.status(409).json({ success: false, code: 'FOLLOW_ACTIVE', message: '请停止船体跟随后再切换定位源' });
        try { selectSource(source, target); }
        catch (error) { return res.status(409).json({ success: false, message: error.message }); }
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
    return { read, get followSource() { return followSource; }, get visionTarget() { return visionTarget; }, guidance: now => followSource === 'uwb+vision' ? evaluate(now) : null,
        stop: () => selectSource('uwb') };
}
