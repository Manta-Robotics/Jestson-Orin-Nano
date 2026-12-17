import { measuredTarget, sameTrack, nearby } from './stereo_follow_gap.js';
import { validRelativeObservation } from './relative_position_control.js';
import { uwbMeasurementUntrusted, uwbTargetIdentity } from './uwb_quality.js';

export function missingPosition(reason) {
  return ['stereo_unavailable', 'uwb_stale', 'uwb_measurement_untrusted', 'position_unavailable'].includes(reason);
}

// This operator request outlives a drive transaction, never an operator stop.
// It cannot produce a drive command. Every acquisition still requires preflight.
export class FollowAcquisition {
  constructor({ source, target, task, now, maxAgeMs }) {
    this.source = source;
    this.target = target;
    this.requestId = task?.request_id;
    this.generation = task?.generation;
    this.maxAgeMs = maxAgeMs;
    this.missingReason = source === 'stereo' ? 'stereo_unavailable' : 'uwb_stale';
    this.locked = false;
    this.visual = null;
    this.radio = null;
    this.wait(now);
  }

  wait(now) {
    this.since = now;
    this.previous = null;
    this.disarmed = false;
  }

  owns(task) {
    return this.source === 'uwb' || (task.target_type === this.target && task.request_id === this.requestId
      && task.generation === this.generation && task.owners.includes('follow'));
  }

  check(telemetry, now) {
    const sample = telemetry.relativeObservation, u = telemetry.uwb;
    if (telemetry.positionSource !== this.source || sample?.target_type !== this.target
        || telemetry.guidanceSource === 'unavailable' || !validRelativeObservation(sample, now, this.maxAgeMs)
        || sample.captured_at_ms < this.since || (this.source !== 'uwb+vision' && sample.source !== this.source))
      return 'searching_target';
    if (sample.source === 'stereo') {
      if (sample.task_request_id !== this.requestId || sample.task_generation !== this.generation
          || !measuredTarget(sample, now, this.target)) return 'searching_target';
      if (this.visual && !sameTrack(this.visual, sample)) return 'follow_target_changed';
    } else {
      if (!u?.online || !u.fresh || uwbMeasurementUntrusted(u)) return 'searching_target';
      if (u.rejectionReason === 'target_identity_changed' || (this.radio && this.radio !== uwbTargetIdentity(u)))
        return 'follow_target_changed';
    }
    return null;
  }

  accepts(telemetry, now) {
    if (this.check(telemetry, now)) return false;
    const sample = telemetry.relativeObservation;
    // A configured fusion session may change which sensor contributes.
    if (sample.source === 'stereo') this.visual ??= sample;
    else this.radio ??= uwbTargetIdentity(telemetry.uwb);
    return true;
  }

  observe(telemetry, now) {
    const reason = this.check(telemetry, now);
    if (reason) {
      this.previous = null;
      return reason;
    }
    const sample = telemetry.relativeObservation, previous = this.previous;
    const radio = sample.source === 'stereo' ? null : uwbTargetIdentity(telemetry.uwb);
    this.previous = { sample, radio };
    if (!previous || previous.sample.frame_id === sample.frame_id || previous.radio !== radio
        || previous.sample.source !== sample.source || !sameTrack(previous.sample, sample)
        || sample.captured_at_ms - previous.sample.captured_at_ms > this.maxAgeMs
        || !nearby(previous.sample, sample)) return 'confirming_target';
    this.locked = true;
    if (radio) this.radio = radio;
    else this.visual = sample;
    return 'position_confirmed';
  }
}

