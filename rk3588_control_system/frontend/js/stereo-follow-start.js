export function stereoVesselStartMode(snapshot) {
    return snapshot?.followSource === 'stereo' && snapshot.visionTarget === 'vessel';
}

// Readiness and the measured point must refer to the same live stereo task.
// This check is for the panel. The server rechecks the observation on start.
export function stereoTargetStartBlocker(snapshot, elapsedMs = 0, target = snapshot?.visionTarget) {
    if (snapshot?.followSource !== 'stereo' || !target || target !== snapshot.visionTarget)
        return '跟随来源或目标已变化';
    if (snapshot.can_start !== true) return snapshot.start_blocker || '等待感知任务就绪';
    const obs = snapshot.state?.observation;
    if (!obs) return '等待双目观测';
    if (obs.source !== 'stereo' || obs.target_type !== target) return '双目目标已变化';
    if (![obs.age_ms, elapsedMs].every(n => Number.isFinite(n) && n >= 0) || obs.age_ms + elapsedMs >= 500
        || (snapshot.state.stereoRig && !(elapsedMs < snapshot.state.stereoRig.ttlMs)))
        return '双目观测已过期';
    const p = obs.position;
    if (obs.status !== 'detected' || obs.depth_valid === false || p?.valid !== true || p.frame !== 'body_frd'
        || ![p.forward_m, p.right_m].every(Number.isFinite) || Math.hypot(p.forward_m, p.right_m) <= 0)
        return '等待有效双目距离';
    return null;
}

export function stereoVesselStartBlocker(snapshot, elapsedMs) {
    return stereoTargetStartBlocker(snapshot, elapsedMs, 'vessel');
}
