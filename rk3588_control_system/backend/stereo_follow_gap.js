// 已在运行的纯双目跟随短时丢点时，给现场检测留出最多 1 秒的重新确认时间。
// COASTING 和 RECOVERING 只允许发中位命令，正常控制继续使用实测双目坐标。
const MAX_GAP_MS = 1000;
const MAX_OBSERVATION_AGE_MS = 500;
const RECOVERY_FRAMES = 2;

export function measuredTarget(observation, now, target) {
  const p = observation?.position;
  const at = observation?.captured_at_ms;
  const vesselRig = target === 'vessel' && observation?.sensor_id === 'stereo-rig';
  return observation?.source === 'stereo' && observation.target_type === target
    && observation.depth_valid !== false && observation.selection_reason !== 'ambiguous'
    && observation.status === 'detected' && typeof observation.frame_id === 'string' && observation.frame_id.length > 0
    && Number.isFinite(at) && at > 0 && at <= now && now - at <= MAX_OBSERVATION_AGE_MS
    && p?.valid === true && p.frame === 'body_frd'
    && [p.forward_m, p.right_m, p.down_m].every(Number.isFinite)
    && (vesselRig ? Math.hypot(p.forward_m, p.right_m) > 0 : p.forward_m > 0);
}

export function sameTrack(previous, next) {
  return ['sensor_id', 'stream_epoch', 'model_id', 'task_request_id', 'task_generation', 'track_id']
    .every(key => previous[key] === next[key])
    && previous.position.calibration_id === next.position.calibration_id;
}

export function nearby(previous, next) {
  const seconds = (next.captured_at_ms - previous.captured_at_ms) / 1000;
  const jumpM = Math.hypot(next.position.forward_m - previous.position.forward_m,
    next.position.right_m - previous.position.right_m);
  return seconds > 0 && jumpM <= 0.30 + 1.2 * seconds;
}

export class StereoFollowGap {
  constructor() {
    this.reset(null);
  }

  reset(sessionId) {
    this.sessionId = sessionId;
    this.anchor = null;
    this.lastReadyAt = null;
    this.startedAt = null;
    this.previousCandidate = null;
    this.confirmations = 0;
    this.stopped = false;
  }

  lose() {
    this.stopped = true;
    return { state: 'LOST', reason: 'stereo_unavailable' };
  }

  step({ sessionId, now, observation, interlockReady }) {
    if (sessionId !== this.sessionId) this.reset(sessionId);
    if (this.stopped || !interlockReady || !Number.isFinite(now)
        || (this.lastReadyAt !== null && now < this.lastReadyAt)) return this.lose();

    const current = measuredTarget(observation, now, 'vessel') ? observation : null;
    if (this.startedAt === null && current) {
      // A newly locked vessel cannot silently take over an active identified track.
      if (this.anchor?.track_id != null && !sameTrack(this.anchor, current)) return this.lose();
      this.anchor = current;
      this.lastReadyAt = now;
      return { state: 'TRACKING' };
    }
    if (!this.anchor || (this.startedAt === null && now - this.lastReadyAt >= MAX_GAP_MS)) return this.lose();
    this.startedAt ??= now;
    const elapsedMs = now - this.startedAt;
    if (elapsedMs < 0 || elapsedMs >= MAX_GAP_MS) return this.lose();

    const previous = this.previousCandidate;
    const associated = current && sameTrack(this.anchor, current) && nearby(this.anchor, current);
    const repeated = associated && previous?.frame_id === current.frame_id
      && previous.captured_at_ms === current.captured_at_ms;
    if (!associated || (previous && !repeated && !nearby(previous, current))) {
      this.confirmations = 0;
      this.previousCandidate = null;
    } else if (!repeated) {
      this.previousCandidate = current;
      this.confirmations += 1;
    }
    if (this.confirmations >= RECOVERY_FRAMES) {
      this.anchor = current;
      this.lastReadyAt = now;
      this.startedAt = null;
      this.previousCandidate = null;
      this.confirmations = 0;
      return { state: 'TRACKING' };
    }
    return this.confirmations > 0
      ? { state: 'RECOVERING', reason: 'stereo_recovering', elapsedMs, confirmations: this.confirmations }
      : { state: 'COASTING', reason: 'stereo_coasting', elapsedMs, confirmations: 0 };
  }
}
