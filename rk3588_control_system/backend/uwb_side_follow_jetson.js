import { advanceSurge, surgeModel } from './uwb_surge_model.js';
// Body-relative side references feed the same relative-IMU controller as rear
// following. Real UWB bearings remain untouched for measurement/coverage checks.
import { UwbFollowController, normalizeAngleDeg } from './uwb_follow.js';
import { holdForMissingUwb } from './uwb_loss_policy.js';
import { UwbSidePrecision } from './uwb_side_precision.js';
import { UwbSideMotion } from './uwb_side_motion.js';
import { uwbMeasurementUntrusted, uwbObservationQuarantined, uwbRawProtection, uwbTargetIdentity } from './uwb_quality.js';

const RAD = Math.PI / 180;
const finite = value => typeof value === 'number' && Number.isFinite(value);
const clamp = (value, low, high) => Math.max(low, Math.min(high, value));
const MIN_RECOVERY_SPAN_MS = 180;
const MAX_TRACK_RECONNECT_MS = 5000;
const COVERAGE_RESERVE_DEG = 8;
const VELOCITY_WINDOW_MS = 420;
const VELOCITY_FRESH_MS = 160;
const MAX_VELOCITY_HOLD_MS = 320;
const COURSE_FILTER_S = 0.8;
const COURSE_TURN_LIMIT_DEG_S = 12;
const median = values => {
  const sorted = values.toSorted((a, b) => a - b);
  return (sorted[Math.floor((sorted.length - 1) / 2)] + sorted[Math.floor(sorted.length / 2)]) / 2;
};
export const FOLLOW_MODES = Object.freeze(['rear', 'side']);
export const SIDE_FOLLOW_DEFAULTS = Object.freeze({
  distance_m: 2, position_gain: 0.4, minimum_target_speed_mps: 0.2,
  motion_confirm_ms: 800, motion_window_ms: 1600, max_speed_mps: 0.8,
  angle_deg: 90, angle_tolerance_deg: 10,
});
export const SIDE_FOLLOW_BOUNDS = Object.freeze({
  distance_m: [0.5, 20], position_gain: [0.05, 1], minimum_target_speed_mps: [0.1, 1],
  motion_confirm_ms: [400, 3000], motion_window_ms: [800, 5000], max_speed_mps: [0.1, 2],
  angle_deg: [30, 90], angle_tolerance_deg: [1, 30],
  pwm_surge_gain_mps_per_percent: [0.005, 0.08],
  pwm_command_deadband_percent: [0, 18], pwm_command_scale: [0.4, 1.4],
});

// The sector is bounded by both bearing and along-track distance.
// Reserve room to accelerate before reaching its edge.
export function sideZoneAlong(distanceM, signedAcross, toleranceDeg) {
  const halfAngle = toleranceDeg * RAD;
  return Math.min(distanceM * Math.sin(halfAngle), Math.max(0, signedAcross) * Math.tan(halfAngle));
}

export class UwbSideFollowController extends UwbFollowController {
  constructor(config = {}) {
    super({ ...config, execution_mode: 'relative_imu', rear_stabilization_enabled: false,
      gps_speed_closed_loop: { ...config.gps_speed_closed_loop, enabled: false } });
    this.options = { ...SIDE_FOLLOW_DEFAULTS, ...config.side_follow };
    this.config.sideFollow = this.options;
    this.receiverFovHalfDeg = config.side_receiver_fov_half_deg ?? 45;
    this.followMode = 'left';
    this.reset();
  }

  reset() {
    super.reset();
    this.history = [];
    this.lastSample = null;
    this.updatedAt = null;
    this.relativeVelocity = { x: 0, y: 0 };
    this.velocityEstimateReady = false;
    this.velocityUpdatedAt = null;
    this.targetCourseDeg = null;
    this.courseAt = null;
    this.coursePending = null;
    this.courseRateDegS = 0;
    this.leadPaceMps = null;
    this.neutralMotorTimeS = 0;
    this.flank = this.followMode === 'side' ? 0 : 1;
    this.flankChangedAt = -Infinity;
    this.flankCourse = null;
    this.flankCandidate = null;
    this.capturingSide = false;
    this.estimatedOwnSurgeMps = 0;
    this.surgeFeedback = null;
    this.ownVelocityEstimate = null;
    this.zoneMotion = null;
    this.sideMotion = new UwbSideMotion();
    this.precision = this.options?.precision?.enabled === true
      ? new UwbSidePrecision(this.options.precision) : null;
    this.motionCandidateAt = null;
    this.motionConfirmed = false;
    this.approachHoldUntil = null;
    this.recovery = null;
    this.lastPoweredSample = null;
    this.targetKey = null;
  }

  setMode(mode, distanceM = this.options.distance_m, angleDeg = this.options.angle_deg, angleToleranceDeg = this.options.angle_tolerance_deg) {
    if (!['side', 'left', 'right'].includes(mode)) throw new Error('invalid_side_follow_mode');
    const [low, high] = SIDE_FOLLOW_BOUNDS.distance_m;
    if (!finite(distanceM) || distanceM < low || distanceM > high
      || distanceM <= this.config.safetyDistanceM + 0.2) throw new Error('invalid_side_distance');
    for (const [value, key] of [[angleDeg, 'angle_deg'], [angleToleranceDeg, 'angle_tolerance_deg']]) {
      const [minimum, maximum] = SIDE_FOLLOW_BOUNDS[key];
      if (!finite(value) || value < minimum || value > maximum) throw new Error('invalid_side_angle');
    }
    this.followMode = mode;
    this.options.distance_m = distanceM;
    this.options.angle_deg = angleDeg;
    this.options.angle_tolerance_deg = angleToleranceDeg;
    this.reset();
  }

  chooseFlank(at, lead, position, ready) {
    // The lead may turn back. Stay on the near side when the new course is
    // sustained and a lateral offset can be resolved above the UWB noise.
    const speed = lead && Math.hypot(lead.x, lead.y);
    if (!ready || !(speed > .39) || at - this.flankChangedAt < 3600) {
      this.flankCandidate = null;
      return;
    }
    const current = Math.sign(this.referenceSettings().desiredBearingDeg);
    const signed = current * (position.y*lead.x - position.x*lead.y) / speed;
    const bearing = Math.atan2(lead.y, lead.x) / RAD;
    if(this.flankCourse!==null && Math.abs(normalizeAngleDeg(bearing-this.flankCourse))<78
      && (this.options.distance_m>1.2 || signed>-.79 || at-this.flankChangedAt<4400)) {
      this.flankCandidate=null;
      return;
    }
    const threshold = Math.max(.58, Math.min(.55*this.options.distance_m, .32*Math.hypot(position.x,position.y)));
    if (signed > -threshold) {
      this.flankCandidate = null;
      return;
    }
    const candidate = this.flankCandidate;
    if (!candidate || at-candidate.last > 310 ||
        Math.abs(normalizeAngleDeg(bearing-candidate.course)) > 28) {
      this.flankCandidate = { start:at, last:at, course:bearing, observations:1 };
      return;
    }
    if (at<=candidate.last) return;
    candidate.last=at;
    candidate.observations++;
    if (at-candidate.start<280 || candidate.observations<4) return;
    this.flank *= -1;
    this.flankChangedAt=at;
    this.flankCourse=bearing;
    this.flankCandidate=null;
    this.targetCourseDeg=bearing;
    this.coursePending=null;
    this.courseRateDegS=0;
    this.capturingSide=false;
    const a=this.relativeImuControl;
    a.curveAmount=0;
    a.coastUntil=null;
    a.lastCorner=-Infinity;
    a.pausedAt=-Infinity;
    a.sternUntil=null;
    a.recoverSign=0;
    a.flankPivotUntil=at+5200;
  }

  referenceSettings() {
    const direction = (this.followMode === 'right' ? -1 : 1) * this.flank;
    return { sideDistanceM: this.options.distance_m, sideAngleDeg: this.options.angle_deg,
      sideAngleToleranceDeg: this.options.angle_tolerance_deg,
      effectiveSide: direction > 0 ? 'left' : direction < 0 ? 'right' : null,
      desiredBearingDeg: direction ? direction * this.options.angle_deg : null };
  }

  coverage(uwb = {}) {
    const reported = (uwb.sensors || []).filter(sensor => !uwb.activeReceiverIds?.length
      || uwb.activeReceiverIds.includes(sensor.receiverId)).map(sensor => sensor.fovHalfDeg).filter(finite);
    return Math.min(this.receiverFovHalfDeg, ...reported);
  }

  preflight(input = {}) {
    const base = super.preflight({ ...input, targetEstimate: null });
    const result = { ...base, followMode: this.followMode, sideDistanceM: this.options.distance_m,
      controlMode: 'relative_manual', requiredFlightMode: 'MANUAL', relativeImuControl: true };
    if (!base.safe) return result;
    const reason = this.coverage(input.telemetry?.uwb) < this.options.angle_deg ? 'side_receiver_coverage_required' : null;
    return { ...result, safe: !reason, reason: reason || 'preflight_ok',
      navigationAvailable: false, navigationReason: 'uwb_imu_only' };
  }

  neutral(reason, extra = {}, safe = true) {
    if (!safe) this.reset();
    const preserveMotion = reason === 'side_velocity_confirming' || reason === 'side_reacquiring'
      || (reason === 'holding_distance' && extra.approachBraking === true);
    if (!preserveMotion) {
      this.velocityUpdatedAt = null;
      this.velocityEstimateReady = false;
      this.history = [];
      this.lastSample = null;
      this.flankCandidate = null;
      this.approachHoldUntil = null;
      this.zoneMotion = null;
      this.precision?.reset();
      this.sideMotion.reset();
      this.coursePending = null;
      this.courseAt = null;
      this.courseRateDegS = 0;
      this.leadPaceMps = null;
      this.motionCandidateAt = null;
      this.motionConfirmed = false;
      this.recovery = null;
      this.lastPoweredSample = null;
    }
    this.relativeImuControl.pause();
    this.relativeImuControl.cruise = 0;
    const measured = finite(extra.bearingDeg) && !['side_measurement_replayed',
      'side_measurement_untrusted', 'side_target_outside_coverage'].includes(reason);
    const desired = this.referenceSettings().desiredBearingDeg;
    const bearingErrorDeg = measured && finite(desired) ? normalizeAngleDeg(extra.bearingDeg - desired) : null;
    return { ...extra, safe, status: extra.status || (safe ? 'waiting_target' : 'stopped'), reason,
      followMode: this.followMode, sideDistanceM: this.options.distance_m,
      ...this.referenceSettings(), bearingDeg: measured ? extra.bearingDeg : null,
      bearingErrorDeg, angleWithinTolerance: finite(bearingErrorDeg) && Math.abs(bearingErrorDeg) <= this.options.angle_tolerance_deg,
      trackingMethod: 'traditional', controlMode: 'relative_manual', requiredFlightMode: 'MANUAL',
      relativeImuControl: true, commandFrame: 'BODY_RELATIVE', pausePropulsion: extra.slewToNeutral !== true,
      gpsSpeedControlActive: false, gpsSpeedControlReason: 'side_uwb_only',
      absoluteSpeedObservable: false, measuredForwardSpeedMps: null,
      speedControlMode: 'uwb_relative',
      throttlePercent: 0, steeringDegrees: 0, forwardSpeedMps: null, desiredSpeedMps: null,
      yawRateDegS: 0, yawRateRadS: 0, velocityNed: null, targetVelocityNedMps: null };
  }

  startPositionRecovery(now) {
    const targetKey = this.targetKey;
    const anchor = this.lastPoweredSample;
    const recovery = this.recovery;
    const courseDeg = this.targetCourseDeg;
    const surgeMps = this.estimatedOwnSurgeMps;
    const ownVelocity = this.ownVelocityEstimate;
    const {flank,flankChangedAt,flankCourse}=this;
    const capturingSide = this.capturingSide;
    this.reset();
    this.targetKey = targetKey;
    this.flank = flank;
    this.flankChangedAt = flankChangedAt;
    this.flankCourse = flankCourse;
    if (anchor && now - anchor.at <= MAX_TRACK_RECONNECT_MS) {
      this.lastPoweredSample = anchor;
      this.recovery = recovery ?? { first: null };
      this.targetCourseDeg = courseDeg;
      this.estimatedOwnSurgeMps = surgeMps;
      this.ownVelocityEstimate = ownVelocity;
      this.capturingSide = capturingSide;
    }
  }

  waitForPosition(now, telemetry, connected, preflight) {
    const result = holdForMissingUwb({ enabled: true, result: preflight, telemetry, connected, now,
      controlMode: 'relative_manual', imuTimeoutMs: this.config.navigationTimeoutMs });
    if (!result.positionWaiting) return this.neutral(result.reason, result, false);
    this.startPositionRecovery(now);
    const u = telemetry.uwb || {};
    if (['suspect', 'rejected', 'quarantined', 'recovering'].includes(u.measurementStatus)
      || u.sensors?.some(uwbObservationQuarantined) || u.rejectionReason === 'guard_evidence_mismatch'
      || u.transport?.connected === false || uwbRawProtection(u, now, {
        safetyDistanceM: this.config.safetyDistanceM,
        uwbTimeoutMs: this.config.uwbTimeoutMs, receiverFovHalfDeg: this.coverage(u),
      })) {
      this.recovery = null;
      this.lastPoweredSample = null;
    }
    return { ...result, followMode: this.followMode, ...this.referenceSettings() };
  }

  observe(t, relative, hasTag, filteredUsb = false) {
    const at = t.uwb.measurementUpdatedAt;
    let previous = this.lastSample;
    if (at === previous?.at) return this.velocityEstimateReady;
    if (previous && at < previous.at) {
      const identity = this.targetKey;
      this.reset();
      this.targetKey = identity;
      previous = null;
    } else if (previous && at - previous.at > this.config.uwbTimeoutMs) {
      this.startPositionRecovery(at);
      previous = null;
    }
    const smoothed = filteredUsb && t.uwb.controlSource === 'smoothed' && finite(t.uwb.zoneAt);
    this.lastSample = { at, relative, distanceM: t.uwb.distanceM, azimuthDeg: t.uwb.azimuthDeg, hasTag, smoothed };
    // IMU removes vessel rotation. Translation remains RELATIVE motion, which
    // feeds the original relative PI; it must never be called target groundspeed.
    // A single implausible fix must not bias the next several velocity fits.
    // Keep the packet clock for replay detection, but leave the fit untouched.
    const anchor = this.history.at(-1);
    const maxSpeed = this.config.prediction.max_target_speed_mps ?? 3;
    if (filteredUsb && this.motionConfirmed && anchor
      && Math.hypot(relative.x - anchor.x, relative.y - anchor.y)
        > maxSpeed * (at - anchor.at) / 1000 + (this.config.prediction.measurement_noise_m ?? .12)) {
      this.velocityEstimateReady = false;
      return false;
    }
    this.history.push({ at, ...relative });
    const windowMs = Math.min(t.uwb.zoneAt && this.motionConfirmed
      ? (smoothed ? 260 : 330) : VELOCITY_WINDOW_MS, this.config.uwbTimeoutMs);
    const velocityStillFresh = !filteredUsb && this.velocityUpdatedAt !== null && at - this.velocityUpdatedAt <= VELOCITY_FRESH_MS;
    this.velocityEstimateReady = velocityStillFresh;
    const shortSide = this.options.distance_m<=1.2 && t.uwb.zoneAt && this.motionConfirmed;
    const span = shortSide ? Math.min(440,this.config.uwbTimeoutMs) : windowMs;
    const historyMs = this.motionConfirmed ? span : Math.max(windowMs, this.options.motion_window_ms);
    this.history = this.history.filter(point => at - point.at <= historyMs);
    let points = this.history.filter(point => at - point.at <= windowMs);
    // A short receiver gap can leave fewer than three fixes in the fast window.
    // On a new trusted fix use a longer fit, always within the UWB timeout.
    if (shortSide && points.length<3 && t.uwb.fresh && t.uwb.measurementStatus==='trusted')
      points = this.history.filter(point => at - point.at <= span);
    if (points.length < 3 || at - points[0].at < 130) return velocityStillFresh;
    const mean = points.reduce((sum, p) => ({ x: sum.x + p.x / points.length,
      y: sum.y + p.y / points.length, time: sum.time + (p.at - at) / 1000 / points.length }), { x: 0, y: 0, time: 0 });
    let denominator = 0, vx = 0, vy = 0;
    for (const p of points) {
      const dt = (p.at - at) / 1000 - mean.time;
      denominator += dt * dt; vx += dt * (p.x - mean.x); vy += dt * (p.y - mean.y);
    }
    const estimate = { x: vx / denominator, y: vy / denominator };
    const speed = Math.hypot(estimate.x, estimate.y);
    if (!finite(speed) || speed > maxSpeed) {
      if (filteredUsb && this.motionConfirmed) this.history.pop();
      return velocityStillFresh;
    }
    if (this.velocityUpdatedAt === null) {
      this.relativeVelocity = estimate;
    } else {
      const mix = 1 - Math.exp(-(at - this.velocityUpdatedAt) / (t.uwb.zoneAt ? 80 : 120));
      this.relativeVelocity.x += mix * (estimate.x - this.relativeVelocity.x);
      this.relativeVelocity.y += mix * (estimate.y - this.relativeVelocity.y);
    }
    this.velocityUpdatedAt = at;
    this.velocityEstimateReady = true;
    return true;
  }

  confirmRecoveredMotion(now, minimumSpeed) {
    if (!this.recovery || now - this.lastPoweredSample.at > this.options.motion_window_ms) return false;
    const lastIndex = this.history.length - 1;
    if (lastIndex < 2) return false;
    const last = this.history[lastIndex];
    const firstIndex = this.history.findLastIndex((point, index) =>
      index <= lastIndex - 2 && last.at - point.at >= MIN_RECOVERY_SPAN_MS);
    if (firstIndex < 0) return false;
    const first = this.history[firstIndex];
    const middle = this.history[Math.floor((firstIndex + lastIndex) / 2)];
    const dx = last.x - first.x, dy = last.y - first.y;
    const movement = Math.hypot(dx, dy);
    if (movement === 0) return false;
    // Both independent increments must support motion in the same direction.
    const progresses = (before, after) => {
      const projected = ((after.x - before.x) * dx + (after.y - before.y) * dy) / movement;
      return projected + 1e-9 >= minimumSpeed * (after.at - before.at) / 1000;
    };
    return progresses(first, middle) && progresses(middle, last);
  }

  canResumeAtLimitedThrust(uwb, distanceM, uncertaintyM) {
    if (!this.recovery || uwb.measurementStatus !== 'trusted' || distanceM < this.options.distance_m) return false;
    const anchor = this.lastPoweredSample;
    const latest = this.lastSample;
    const gapMs = latest.at - anchor.at;
    if (gapMs <= 0) return false;
    const dx = latest.relative.x - anchor.relative.x, dy = latest.relative.y - anchor.relative.y;
    const shift = Math.hypot(dx, dy);
    const maxRelativeSpeed = this.config.prediction.max_target_speed_mps ?? 3;
    if (shift > uncertaintyM + maxRelativeSpeed * gapMs / 1000) return false;

    const first = this.recovery.first;
    if (!first || latest.at - first.at > 2 * this.config.uwbTimeoutMs) {
      if (gapMs <= MAX_TRACK_RECONNECT_MS) this.recovery.first = latest;
      return false;
    }
    const dtMs = latest.at - first.at;
    if (dtMs <= 0) return false;
    const stepX = latest.relative.x - first.relative.x, stepY = latest.relative.y - first.relative.y;
    const step = Math.hypot(stepX, stepY);
    if (step < uncertaintyM / 20 || step > uncertaintyM + maxRelativeSpeed * dtMs / 1000) return false;

    const firstShift = Math.hypot(first.relative.x - anchor.relative.x, first.relative.y - anchor.relative.y);
    const displaced = Math.min(firstShift, shift) > uncertaintyM + 1e-9;
    if (first.at - anchor.at <= this.options.motion_window_ms + this.config.uwbTimeoutMs) {
      // Similar pre-loss and post-loss positions can occur when the hull was
      // coasting alongside the target. Require two measured increases in range.
      const middle = this.history.find(point => point.at >= (first.at + latest.at) / 2 && point.at < latest.at);
      const middleRange = middle ? Math.hypot(middle.x, middle.y) : first.distanceM;
      return displaced || (dtMs >= MIN_RECOVERY_SPAN_MS && middleRange - first.distanceM >= uncertaintyM / 8
        && latest.distanceM - middleRange >= uncertaintyM / 8 && latest.distanceM - first.distanceM >= uncertaintyM / 2);
    }
    if (!displaced) return false;
    return (stepX * dx + stepY * dy) / shift >= uncertaintyM / 6;
  }

  motionConfirmationDelay(minimumSpeed, uncertaintyM) {
    const drift=this.zoneMotion?.drift;
    const movingWater=drift && (this.options.distance_m>1.2 ? drift.peak>.14 || Math.hypot(drift.x,drift.y)>.10 : drift.peak>.52);
    const history=movingWater ? this.zoneMotion.startup : this.history;
    if(movingWater) {
      if(!history || history.length<6) return null;
      const first=history.slice(0,3),last=history.slice(-3);
      const delta=k=>median(last.map(q=>q[k]))-median(first.map(q=>q[k]));
      if(Math.hypot(delta('x'),delta('y'))<.62) return null;
    }
    const last = history.at(-1);
    // The shared responsive filter already averages endpoints. Use the
    // configured interval only for continuous, fully admitted USB motion.
    const smoothed = !movingWater && this.lastSample?.smoothed === true;
    const span = Math.min(this.options.motion_window_ms,
      Math.ceil(this.options.motion_confirm_ms * (smoothed ? 1 : 1.25)));
    const first = history.findLastIndex((point, index) =>
      history.length - index >= 5 && last.at - point.at >= span);
    if (first < 0) return null;
    const points = history.slice(first);
    if (smoothed && points.some((p, i) => i && p.at - points[i-1].at > 250)) return null;
    const anchors = Array.from({ length: 4 }, (_, index) => {
      const part = points.slice(Math.floor(index * points.length / 4), Math.floor((index + 1) * points.length / 4));
      return { at: median(part.map(point => point.at)), x: median(part.map(point => point.x)), y: median(part.map(point => point.y)) };
    });
    const start = anchors[0], end = anchors.at(-1);
    const dx = end.x - start.x, dy = end.y - start.y;
    const distance = Math.hypot(dx, dy);
    const elapsedMs = end.at - start.at;
    if (distance < minimumSpeed * elapsedMs / 1000) return null;
    // A single step can dominate the total displacement. Require sustained
    // progress across three time intervals before allowing the first thrust.
    const sustained = anchors.slice(1).every((after, index) => {
      const before = anchors[index];
      const progress = ((after.x - before.x) * dx + (after.y - before.y) * dy) / distance;
      return progress >= 0.8 * minimumSpeed * (after.at - before.at) / 1000 && progress <= 0.66 * distance;
    });
    if (!sustained) return null;
    const tolerance = Math.min(0.05, 0.35 * uncertaintyM);
    const linear = points.every(point => {
      const timeFraction = (point.at - start.at) / elapsedMs;
      return Math.hypot(point.x - start.x - timeFraction * dx, point.y - start.y - timeFraction * dy) <= tolerance;
    });
    return linear ? 0 : MIN_RECOVERY_SPAN_MS;
  }

  confirmMotion(now, uncertaintyM) {
    if (this.motionConfirmed) return true;
    const minimumSpeed = this.options.minimum_target_speed_mps;
    if (this.confirmRecoveredMotion(now, minimumSpeed)) {
      this.motionConfirmed = true;
    } else {
      const delayMs = this.motionConfirmationDelay(minimumSpeed, uncertaintyM);
      if (delayMs === null) {
        this.motionCandidateAt = null;
      } else {
        this.motionCandidateAt ??= this.lastSample.at;
        this.motionConfirmed = this.lastSample.at - this.motionCandidateAt >= delayMs;
      }
    }
    if (this.motionConfirmed) this.recovery = null;
    return this.motionConfirmed;
  }

  updateOwnSurge(acceleration, yaw, motorPercent) {
    const model = this.config.relativeNmpc;
    const drive = finite(motorPercent) ? motorPercent : this.relativeImuControl.throttle;
    this.neutralMotorTimeS = motorPercent === 0 ? this.neutralMotorTimeS + this.stepS : 0;
    const throttle = clamp(drive / this.config.relativeThrottleLimitPercent, 0, 1);
    const gain = this.options.pwm_surge_gain_mps_per_percent;
    const calibratedPwm = finite(motorPercent) && finite(gain) && gain >= 0.005 && gain <= 0.08;
    const estimatedSteadySurge = calibratedPwm ? clamp(gain * motorPercent, 0, this.config.maxSpeedMps)
      : model.model_cruise_speed_mps * Math.pow(throttle, model.surge_map_exponent);
    const weight = 1 - Math.exp(-this.stepS / model.surge_time_constant_s);
    this.estimatedOwnSurgeMps = this.surgeFeedback
      ? advanceSurge(this.estimatedOwnSurgeMps, this.surgeFeedback.steadyMps, this.stepS)
      : this.estimatedOwnSurgeMps + weight * (estimatedSteadySurge - this.estimatedOwnSurgeMps);
    const nominal = { x: this.estimatedOwnSurgeMps * Math.cos(yaw), y: this.estimatedOwnSurgeMps * Math.sin(yaw) };
    if (!acceleration) {
      this.ownVelocityEstimate = nominal;
      return;
    }
    const current = this.ownVelocityEstimate ?? nominal;
    // The thrust model anchors bias over time. Integrate the measured vector
    // for the short maneuvers to retain sway and the motion during a turn.
    const drift = Math.exp(-this.stepS / 1.35);
    this.ownVelocityEstimate = Object.fromEntries(['x', 'y'].map(key => [key, nominal[key] + clamp(
      drift * (current[key] - nominal[key] + clamp(acceleration[key], -0.9, 0.9) * this.stepS), -0.45, 0.45)]));
  }

  updateZoneVelocity(now, yaw, rate, acceleration, relative, centerAt, repeated, smoothed = false) {
    // Integrate the applied control and the IMU over a short window. Estimate
    // target translation from changes in the de-rotated UWB vector over it.
    const dt = this.stepS;
    const m = this.zoneMotion ??= { u:0, v:0, force:0, x:0, y:0, samples:[] };
    const { u, v } = m;
    const cos = Math.cos(yaw), sin = Math.sin(yaw);
    const du = .2455*m.force - .545*u - .762*u*u - 1.337*v*rate - 3.173*Math.abs(v) - .341*rate*rate;
    const dv = -1.509*v - 1.428*v*Math.abs(v) - .973*u*rate - .101*rate;
    const measured = acceleration ? acceleration.x*cos + acceleration.y*sin + v*rate : du;
    m.u = clamp(u + dt*(du + .32*clamp(measured-du,-.6,.6)),0,2.1);
    m.v = clamp(v + dt*dv,-.42,.42);
    const drive = .174*Math.max(0,this.relativeImuControl.throttle-8);
    m.force += (1-Math.exp(-dt/.148))*(drive-m.force);
    let vx = m.u*cos - m.v*sin;
    let vy = m.u*sin + m.v*cos;
    const drift=m.drift ??= { x:0,y:0,ux:vx,uy:vy,peak:0 };
    // At startup the motors are idle. Leaking the drift estimate toward
    // zero too rapidly makes hull drift look like leader travel.
    const acquiring = !this.motionConfirmed && this.targetCourseDeg === null;
    const decay=Math.exp(-dt/(acquiring ? 18 : 3.8));
    // Integrate only the acceleration the motor model did not predict.
    // A short decay bounds IMU bias while retaining back-and-forth motion.
    drift.x=clamp(decay*drift.x+(acceleration ? dt*acceleration.x-(vx-drift.ux) : 0),-.98,.98);
    drift.y=clamp(decay*drift.y+(acceleration ? dt*acceleration.y-(vy-drift.uy) : 0),-.98,.98);
    drift.ux=vx;
    drift.uy=vy;
    drift.peak=Math.max(drift.peak*Math.exp(-dt/3),acceleration?Math.hypot(acceleration.x,acceleration.y):0);
    // At short range use the integrated through-water motor model as
    // the reference for relative travel. Low-frequency current then
    // appears in both desired and estimated speeds in the same frame.
    if (this.options.distance_m>1.2) {
      vx+=drift.x;
      vy+=drift.y;
    }
    m.x += dt*vx;
    m.y += dt*vy;
    const age = clamp((now-centerAt)/1000,0,.25);
    if (repeated || centerAt <= (m.samples.at(-1)?.at ?? -Infinity)) return;
    const fix={at:centerAt, x:relative.x+m.x-age*vx, y:relative.y+m.y-age*vy};
    m.samples.push(fix);
    m.startup??=[];
    m.startup.push(fix);
    m.startup=m.startup.filter(p=>centerAt-p.at<=2600);
    // USB coordinates have already been low-pass filtered upstream.
    // Use less additional lag once a course is established.
    const responsive = smoothed && this.motionConfirmed;
    m.samples = m.samples.filter(p=>centerAt-p.at <= (responsive ? 380 : 530));
    if (m.samples.length<4 || centerAt-m.samples[0].at < (responsive ? 260 : 290)) return;
    const n = m.samples.length;
    const average = m.samples.reduce((sum,p)=>sum+(p.at-centerAt)/n,0);
    let sx=0, sy=0, weight=0;
    for(const p of m.samples) {
      const t=(p.at-centerAt-average)/1000;
      sx+=t*(p.x-m.x); sy+=t*(p.y-m.y); weight+=t*t;
    }
    if (Math.hypot(sx,sy)/weight > (this.config.prediction.max_target_speed_mps ?? 3)) return;
    const tau = responsive ? .115 : (this.options.distance_m <= 1.2 ? .24 : .145);
    const mix = m.lead ? 1 - Math.exp(-dt/tau) : 1;
    m.lead ??= { x:0, y:0 };
    m.lead.x+=mix*(sx/weight-m.lead.x);
    m.lead.y+=mix*(sy/weight-m.lead.y);
    // A short speed fit also contains the follower's own acceleration.
    // Use a slower estimate to match pace once startup is complete.
    if (responsive) {
      const speed = Math.hypot(m.lead.x, m.lead.y);
      m.paceSince ??= centerAt;
      m.paceMps ??= speed;
      m.paceMps += (1 - Math.exp(-dt / .65)) * clamp(speed - m.paceMps, -.85, .85);
    }
    m.at=centerAt;
  }

  updateTargetCourse(relativeVelocity, useFormation, at, lead) {
    // UWB/IMU measures relative motion. The thrust model removes the follower's
    // estimated contribution for course guidance, not absolute speed feedback.
    const quietHull = useFormation && this.neutralMotorTimeS >= 0.55 && this.estimatedOwnSurgeMps < 0.075;
    const ownVelocity = quietHull ? { x: 0, y: 0 } : this.ownVelocityEstimate ?? { x: 0, y: 0 };
    const dt = useFormation && this.courseAt !== null ? clamp((at - this.courseAt) / 1000, 0, 0.25) : this.stepS;
    this.courseAt = at;
    const rateMix = 1 - Math.exp(-dt / 0.55);
    this.courseRateDegS *= 1 - rateMix;
    const vx = lead?.x ?? (relativeVelocity.x + ownVelocity.x);
    const vy = lead?.y ?? (relativeVelocity.y + ownVelocity.y);
    const speed = Math.hypot(vx, vy);
    // Acquisition calls for sustained motion. Once a course is established,
    // keep updating it through a deliberate slow turn above the noise floor.
    const minimumCourseSpeed = this.targetCourseDeg === null ? this.options.minimum_target_speed_mps
      : Math.max(0.08, 0.5 * this.options.minimum_target_speed_mps);
    if (speed < minimumCourseSpeed) {
      this.coursePending = null;
      return;
    }
    const observedCourse = Math.atan2(vy, vx) / RAD;
    if (this.targetCourseDeg === null) {
      this.targetCourseDeg = observedCourse;
      return;
    }
    const courseError = normalizeAngleDeg(observedCourse - this.targetCourseDeg);
    // When the lead stops, small errors in the follower surge model can appear
    // as a new course with substantial lateral speed. Keep the established
    // course until there is enough motion to distinguish a turn from that error.
    if (useFormation && this.leadPaceMps !== null && this.leadPaceMps < 0.14
      && speed < 0.22 && speed * Math.cos(courseError * RAD) < 0.09) {
      this.coursePending = null;
      return;
    }
    // Near a stop a small error in modeled surge can reverse the estimate.
    if (!useFormation && Math.abs(courseError) > 90 && speed < 2 * this.options.minimum_target_speed_mps) return;
    const cruise = useFormation && this.lastSample && this.options.angle_deg === 90 && this.options.angle_tolerance_deg > 10
      ? clamp((speed - 0.55) / 0.5, 0, 1) : 0;
    if (useFormation && Math.abs(courseError) > 28 + 25 * cruise) {
      // A consistent new direction can replace an old course even during a
      // slow turn. A fixed angle gate permanently froze the previous course.
      if (!this.coursePending || Math.abs(normalizeAngleDeg(observedCourse - this.coursePending.angle)) > 22) {
        this.coursePending = { at, angle: observedCourse };
      }
      if (at - this.coursePending.at < (quietHull ? 160 : 320)) return;
    } else this.coursePending = null;
    const step = (COURSE_TURN_LIMIT_DEG_S + cruise * 24) * dt;
    const weight = 1 - Math.exp(-dt / (quietHull ? 0.44 : COURSE_FILTER_S - 0.5 * cruise));
    const correction = clamp(weight * courseError, -step, step);
    this.targetCourseDeg = normalizeAngleDeg(this.targetCourseDeg + correction);
    if (dt > 0) this.courseRateDegS += rateMix * correction / dt;
  }

  hasStoppingRoom(now, distanceM, uncertaintyM, relative, ageS) {
    const control = this.relativeImuControl;
    if (control.throttle <= 0) return false;
    const c = this.config;
    const last = this.lastPoweredSample;
    const range = last && now - last.at <= c.uwbTimeoutMs ? Math.min(distanceM, last.distanceM) : distanceM;
    const radialSpeed = (relative.x * this.relativeVelocity.x + relative.y * this.relativeVelocity.y) / distanceM;
    const closingSpeed = Math.max(this.options.max_speed_mps, -radialSpeed, -control.rangeRate);
    const motor = Math.min(c.relativeThrottleLimitPercent, control.throttle + Math.abs(control.steering) * 100 / 45);
    const rampS = motor / c.throttleDecelPercentS;
    const deceleration = Math.max(0.05, c.prediction.braking_deceleration_mps2 ?? 0.3);
    const stoppingRoom = closingSpeed * (ageS + this.stepS + rampS) + closingSpeed ** 2 / (2 * deceleration);
    return range > c.safetyDistanceM + uncertaintyM + stoppingRoom;
  }

  // Raw frames can veto thrust or establish sample continuity. Position, bearing
  // and capture time must come from the same admitted fix as the shared UWB view.
  zoneMeasurement(u, frames, now) {
    if (this.precision || this.options.angle_deg !== 90 || this.options.angle_tolerance_deg <= 10
      || u?.source !== 'USB_SERIAL' || !u.online || !u.fresh || u.transport?.connected !== true
      || u.measurementStatus !== 'trusted' || uwbMeasurementUntrusted(u) || u.rejectionReason
      || !finite(u.measurementUpdatedAt) || u.measurementUpdatedAt > now
      || now - u.measurementUpdatedAt > this.config.uwbTimeoutMs || u.activeReceiverIds?.length !== 1) return u;
    const receiver = u.sensors?.find(s => s.receiverId === u.activeReceiverIds[0]);
    if (receiver?.tagId == null
      || u.distanceM <= this.config.safetyDistanceM + (this.config.prediction.measurement_noise_m ?? .12)) return u;
    const at = u.measurementUpdatedAt;
    const samples = new Map();
    for (const frame of frames) {
      if (frame.accepted === true && finite(frame.at) && frame.stream === u.streamId && frame.tag === receiver.tagId
        && frame.receiver === receiver.receiverId && frame.at <= at && at - frame.at <= 215)
        samples.set(frame.at, frame.distanceM);
    }
    // An early stop uses range only. A corroborated approach can consume
    // the safety margin before a lagging smoother and the motors respond.
    const recent = [...samples].filter(([, d]) => finite(d) && d > 0).sort((a, b) => a[0] - b[0]);
    let closingGuard = false;
    if (recent.length >= 7 && recent.at(-1)[0] === at && now - at <= VELOCITY_FRESH_MS) {
      const first = recent.slice(0, 3), last = recent.slice(-3);
      const spanS = (last[1][0] - first[1][0]) / 1000;
      const distance = median(last.map(p => p[1]));
      const decrease = median(first.map(p => p[1])) - distance;
      const floor = this.config.safetyDistanceM + (this.config.prediction.measurement_noise_m ?? .12);
      const middle = median(recent.slice(2, -2).map(p => p[1]));
      closingGuard = spanS >= .09 && distance < 2.3 && decrease >= .04
        && middle - distance >= .012 && distance + decrease - middle >= .012
        && distance - decrease / spanS * (1.2 + (now - at) / 1000) <= floor;
    }
    return { ...u, zoneAt: at, zoneSamples: samples.has(at) ? samples.size : 0, closingGuard };
  }

  trackApplied(throttle, steering = 0) {
    this.relativeImuControl.throttle = throttle;
    this.relativeImuControl.steering = steering;
    if (throttle > 0 && this.motionConfirmed && this.velocityEstimateReady && this.lastSample?.hasTag) {
      this.lastPoweredSample = this.lastSample;
    }
  }

  update({ now = Date.now(), telemetry: t = {}, connected = false } = {}) {
    const preflight = this.preflight({ now, telemetry: t, connected });
    if (t.uwb?.rejectionReason === 'target_identity_changed') return this.neutral('target_identity_changed', {}, false);
    if (preflight.reason === 'uwb_stale') return this.waitForPosition(now, t, connected, preflight);
    if (!preflight.safe) return this.neutral(preflight.reason, preflight, false);
    this.stepS = this.updatedAt === null ? 0.1 : clamp((now - this.updatedAt) / 1000, 0, 0.25);
    this.updatedAt = now;
    const yaw = t.attitude.yaw * RAD;
    const imu = t.imuAcceleration;
    const useFormation = !t.positionSource || t.positionSource === 'uwb';
    const acceleration = useFormation && imu && finite(imu.updatedAt) && imu.updatedAt <= now && now - imu.updatedAt <= 180
      && finite(imu.northMps2) && finite(imu.eastMps2) && Math.hypot(imu.northMps2, imu.eastMps2) <= 2.5
      ? { x: imu.northMps2, y: imu.eastMps2 } : null;
    const feedback = t.surgeFeedback;
    this.surgeFeedback = useFormation && !this.precision && !t.uwb?.stereoFallback && feedback
      && now >= feedback.at && now - feedback.at <= surgeModel.maxAgeMs ? feedback : null;
    this.updateOwnSurge(acceleration, yaw, useFormation ? t.sideMotorPercent : null);
    const u = t.uwb;
    const filteredUsb = useFormation && !this.precision && u.source === 'USB_SERIAL' && !u.stereoFallback;
    if (filteredUsb && (u.transport?.connected !== true || u.rejectionReason
      || u.measurementStatus !== 'trusted' || !finite(u.measurementUpdatedAt)))
      return this.neutral('side_measurement_untrusted');
    const selected = (u.sensors || []).filter(sensor => !u.activeReceiverIds?.length || u.activeReceiverIds.includes(sensor.receiverId));
    if (filteredUsb && (!selected.length || selected.some(sensor => sensor.tagId == null || sensor.fresh === false)))
      return this.neutral('side_measurement_untrusted');
    if (uwbMeasurementUntrusted(u)) return this.neutral('side_measurement_untrusted');
    const key = u.stereoFallback ? this.targetKey : uwbTargetIdentity(u);
    if (this.targetKey !== null && key !== this.targetKey) return this.neutral('target_identity_changed', {}, false);
    this.targetKey = key;
    const c = this.config, distanceM = preflight.distanceM;
    const bearingDeg = normalizeAngleDeg(preflight.azimuthDeg * c.bearingSign * c.bearingScale + c.bearingOffsetDeg);
    const relativeBodyM = { x: distanceM * Math.cos(bearingDeg * RAD), y: distanceM * Math.sin(bearingDeg * RAD) };
    const uncertaintyM = Math.max(c.prediction.measurement_noise_m ?? 0.12,
      ...selected.map(sensor => finite(sensor.filterUncertaintyM) ? sensor.filterUncertaintyM : 0));
    const base = { ...preflight, distanceM, bearingDeg, relativeBodyM, uncertaintyM, zoneSamples: u.zoneSamples };
    // Smoothing must never hide a near raw range (including a partial DIST).
    const rawFloor = c.safetyDistanceM + (filteredUsb ? uncertaintyM : 0);
    const rawGuard = uwbRawProtection(u, now, { safetyDistanceM: rawFloor,
      uwbTimeoutMs: c.uwbTimeoutMs, receiverFovHalfDeg: this.coverage(u) });
    if (rawGuard) return this.neutral(rawGuard, { ...base,
      ...(rawGuard === 'holding_distance' ? { status: 'holding', holdingDistanceM: rawFloor } : {}) });
    if (distanceM <= c.safetyDistanceM + uncertaintyM)
      return this.neutral('holding_distance', { ...base, status: 'holding', holdingDistanceM: c.safetyDistanceM + uncertaintyM });
    const receiverBearing = u.stereoFallback ? bearingDeg
      : normalizeAngleDeg(u.azimuthDeg * c.bearingSign * c.bearingScale + c.bearingOffsetDeg);
    if (Math.max(Math.abs(receiverBearing), Math.abs(bearingDeg)) > this.coverage(u))
      return this.neutral('side_target_outside_coverage', base);
    const centerAt = u.zoneAt ?? u.measurementUpdatedAt;
    const ageS = (now - centerAt) / 1000;
    if (this.recovery && u.measurementUpdatedAt <= this.lastPoweredSample.at)
      return this.neutral('side_measurement_replayed', base);
    const repeated = this.lastSample?.at === u.measurementUpdatedAt;
    if (repeated && (Math.abs(this.lastSample.distanceM - u.distanceM) > 1e-5
      || Math.abs(normalizeAngleDeg(this.lastSample.azimuthDeg - u.azimuthDeg)) > 1e-5))
      return this.neutral('side_measurement_replayed', base);
    const acquisitionYaw = (t.attitude.yaw + preflight.measuredYawRateDegS * (centerAt - t.attitude.updatedAt) / 1000) * RAD;
    const relative = repeated ? this.lastSample.relative
      : { x: relativeBodyM.x * Math.cos(acquisitionYaw) - relativeBodyM.y * Math.sin(acquisitionYaw),
        y: relativeBodyM.x * Math.sin(acquisitionYaw) + relativeBodyM.y * Math.cos(acquisitionYaw) };
    if (filteredUsb && this.lastSample && u.measurementUpdatedAt < this.lastSample.at)
      return this.neutral('side_measurement_replayed', base);
    const observed = this.observe(t, relative, selected.some(sensor => sensor.tagId != null), filteredUsb);
    if (filteredUsb && u.closingGuard) this.approachHoldUntil = u.measurementUpdatedAt + 300;
    if (filteredUsb && this.approachHoldUntil !== null && u.measurementUpdatedAt <= this.approachHoldUntil) {
      // A projected approach stops output immediately. Continue measuring
      // the same trusted target while coasting. A raw or admitted near fix
      // above always clears motion evidence and requires fresh confirmation.
      const holding = { ...base, status: 'holding', holdingDistanceM: rawFloor, brakingActive: true };
      if (!this.motionConfirmed || !observed || now - this.velocityUpdatedAt > VELOCITY_FRESH_MS)
        return this.neutral('holding_distance', holding);
      this.lastPoweredSample = null;
      this.flankCandidate = null;
      this.coursePending = null;
      return this.neutral('holding_distance', { ...holding, approachBraking: true });
    }
    if (filteredUsb && this.motionConfirmed && (!observed || now - this.velocityUpdatedAt > VELOCITY_FRESH_MS)) {
      // Keep an established course briefly, never steer, accelerate, swap
      // flanks or refresh the powered anchor from an unverified velocity.
      this.velocityEstimateReady = false;
      this.flankCandidate = null;
      const elapsed = now - this.velocityUpdatedAt;
      if (this.flank && finite(this.targetCourseDeg) && this.velocityUpdatedAt !== null
          && elapsed <= Math.min(MAX_VELOCITY_HOLD_MS, c.uwbTimeoutMs)) {
        const margin = uncertaintyM + elapsed / 1000 * (c.prediction.velocity_uncertainty_mps ?? .2);
        const slewToNeutral = !repeated && ageS <= .16 && this.hasStoppingRoom(now, distanceM, margin, relative, ageS);
        return this.neutral('side_reacquiring', { ...base, status: 'recovering', slewToNeutral,
          velocityAgeMs: elapsed, estimatedTargetCourseDeg: this.targetCourseDeg });
      }
      // An unchanged fix cannot renew velocity. Wait at neutral until the
      // original UWB timeout before clearing a course solely for missing data.
      if (repeated && now - u.measurementUpdatedAt <= c.uwbTimeoutMs)
        return this.neutral('side_reacquiring', { ...base, status: 'recovering', velocityAgeMs: elapsed });
      // A long interruption needs independent motion evidence before restart.
      const { targetKey, flank } = this;
      this.reset();
      this.targetKey = targetKey;
      this.flank = flank;
      return this.neutral('side_velocity_confirming', base);
    }
    if (useFormation && !repeated) this.sideMotion.observe({ at: u.measurementUpdatedAt, position: relative,
      initialVelocity: this.relativeVelocity, uncertaintyM,
      ownAcceleration: acceleration && Math.abs(imu.updatedAt - u.measurementUpdatedAt) <= 140 ? acceleration : null });
    if (!observed) this.motionCandidateAt = null;
    const slewToNeutral = this.hasStoppingRoom(now, distanceM, uncertaintyM, relative, ageS);
    if (!observed && !this.recovery) {
      // Continue integrating the IMU when the UWB time span is still too
      // short for a velocity estimate. This never authorizes a motor command.
      if (useFormation && !this.precision && this.options.angle_deg === 90
        && this.options.angle_tolerance_deg > 10 && this.coverage(u)>=90+this.options.angle_tolerance_deg+COVERAGE_RESERVE_DEG)
        this.updateZoneVelocity(now, yaw, preflight.measuredYawRateDegS*RAD, acceleration, relative, centerAt, repeated);
      return this.neutral('side_velocity_confirming', { ...base, slewToNeutral });
    }
    const motion = useFormation && observed ? this.sideMotion.estimate(now, acceleration) : null;
    const relativeVelocity = observed ? { ...this.relativeVelocity } : { x: 0, y: 0 };
    if (motion) {
      const mix = u.zoneAt ? 0.24 : 0.5;
      relativeVelocity.x += mix * (motion.velocity.x - relativeVelocity.x);
      relativeVelocity.y += mix * (motion.velocity.y - relativeVelocity.y);
    }
    const cos = Math.cos(yaw), sin = Math.sin(yaw);
    const r = (!u.zoneAt ? motion?.position : null) ?? { x: relative.x + relativeVelocity.x * ageS,
      y: relative.y + relativeVelocity.y * ageS };
    const coverageDeg = this.coverage(u);
    const operatingAngleDeg = Math.min(this.options.angle_deg, coverageDeg - COVERAGE_RESERVE_DEG);
    const relativeVelocityBodyMps = { x: relativeVelocity.x * cos + relativeVelocity.y * sin,
      y: -relativeVelocity.x * sin + relativeVelocity.y * cos };
    const currentBody = { x: r.x * cos + r.y * sin, y: -r.x * sin + r.y * cos };
    // Forward clearance is identical on either flank, including before acquisition.
    if (this.options.angle_deg < 90 && this.relativeImuControl.throttle < .01
      && currentBody.x < this.options.distance_m * Math.cos(this.options.angle_deg * RAD) - c.rangeDeadbandM
      && relativeVelocityBodyMps.x <= .01)
      return this.neutral('side_target_behind_reference', base);
    const wide = useFormation && !this.precision && operatingAngleDeg === 90
      && this.options.angle_tolerance_deg > SIDE_FOLLOW_DEFAULTS.angle_tolerance_deg
      && coverageDeg >= operatingAngleDeg + this.options.angle_tolerance_deg + COVERAGE_RESERVE_DEG;
    if (wide) this.updateZoneVelocity(now, yaw, preflight.measuredYawRateDegS*RAD, acceleration,
      relative, centerAt, repeated, filteredUsb && u.controlSource === 'smoothed');
    const zoneLead = wide && now - this.zoneMotion.at < 280 ? this.zoneMotion.lead : null;
    const confirmed = observed && this.confirmMotion(now, uncertaintyM);
    const limitedRecovery = !confirmed && this.canResumeAtLimitedThrust(u, distanceM, uncertaintyM);
    if (!confirmed && !limitedRecovery) return this.neutral('side_velocity_confirming', { ...base, slewToNeutral });
    if (confirmed && (!useFormation || !repeated)) {
      this.updateTargetCourse(this.targetCourseDeg === null ? zoneLead ?? this.relativeVelocity : relativeVelocity, useFormation, u.measurementUpdatedAt, zoneLead);
    }
    const freshMotion = confirmed && !limitedRecovery && !repeated && u.fresh === true
      && u.measurementStatus === 'trusted' && ageS <= .25;
    if (this.flank && wide && !repeated) {
      this.chooseFlank(centerAt, zoneLead, r, freshMotion && u.zoneSamples >= 3);
    }
    const courseRad = (this.targetCourseDeg ?? t.attitude.yaw) * RAD;
    const coursePosition = {
      x: r.x * Math.cos(courseRad) + r.y * Math.sin(courseRad),
      y: -r.x * Math.sin(courseRad) + r.y * Math.cos(courseRad),
    };
    if (filteredUsb && confirmed && !finite(this.targetCourseDeg))
      return this.neutral('side_velocity_confirming', base);
    if (!this.flank) {
      // Pick the nearer slot once, using the same confirmed course as formation control.
      // Positive cross-track means the target is to our right, so we follow on its left.
      if (!freshMotion || !finite(this.targetCourseDeg)) {
        return this.neutral('side_velocity_confirming', { ...base, slewToNeutral });
      }
      this.flank = Math.sign(coursePosition.y) || Math.sign(currentBody.y) || 1;
    }
    const settings = this.referenceSettings();
    const operatingBearingDeg = Math.sign(settings.desiredBearingDeg) * operatingAngleDeg;
    const courseVelocity = {
      x: relativeVelocity.x * Math.cos(courseRad) + relativeVelocity.y * Math.sin(courseRad),
      y: -relativeVelocity.x * Math.sin(courseRad) + relativeVelocity.y * Math.cos(courseRad),
    };
    const nominalAlong = settings.sideDistanceM * Math.cos(operatingBearingDeg * RAD);
    const nominalAcross = settings.sideDistanceM * Math.sin(operatingBearingDeg * RAD);
    const signedAcross = Math.sign(nominalAcross) * coursePosition.y;
    if (useFormation && signedAcross < -0.15) this.capturingSide = true;
    if (signedAcross >= 0.55 * Math.abs(nominalAcross)) this.capturingSide = false;
    // Change sides behind the target. Hold the current side until there is
    // enough longitudinal clearance to cross, then keep that clearance until
    // the requested side has been acquired.
    const sternOffset = Math.max(nominalAlong, 0.7 * settings.sideDistanceM, c.safetyDistanceM + uncertaintyM + 0.65);
    const crossingFraction = this.capturingSide ? clamp((0.55 * Math.abs(nominalAcross) - signedAcross)
      / Math.max(0.2, 0.55 * Math.abs(nominalAcross)), 0, 1) : 0;
    const sectorMode = wide && confirmed;
    const useZone = sectorMode && !this.capturingSide && signedAcross > 0;
    const sectorAlongM = useZone ? sideZoneAlong(settings.sideDistanceM, signedAcross, settings.sideAngleToleranceDeg) : 0;
    const freeAlongM = 0.4 * sectorAlongM;
    const targetAlong = useZone ? clamp(coursePosition.x, -freeAlongM, freeAlongM)
      : nominalAlong + crossingFraction * (sternOffset - nominalAlong);
    const targetAcross = this.capturingSide && coursePosition.x < sternOffset && signedAcross < 0
      ? coursePosition.y : nominalAcross;
    const leadAcceleration = confirmed ? motion?.targetAcceleration : null;
    const alongAcceleration = !leadAcceleration ? 0
      : leadAcceleration.x * Math.cos(courseRad) + leadAcceleration.y * Math.sin(courseRad);
    const courseErrorDeg = normalizeAngleDeg(courseRad / RAD - t.attitude.yaw);
    const speedLimit = limitedRecovery ? Math.min(this.options.max_speed_mps, c.prediction.max_speed_mps ?? 0.35, 0.35) : this.options.max_speed_mps;
    const pwmGain = this.options.pwm_surge_gain_mps_per_percent;
    const commandScale = this.options.pwm_command_scale;
    const commandDeadband = this.options.pwm_command_deadband_percent;
    const validCalibration = finite(pwmGain) && pwmGain >= 0.005 && pwmGain <= 0.08
      && finite(commandScale) && commandScale >= 0.4 && commandScale <= 1.4
      && finite(commandDeadband) && commandDeadband >= 0 && commandDeadband <= 18;
    let pace = null;
    if (useFormation && confirmed && motion && validCalibration && finite(t.sideMotorPercent) && this.targetCourseDeg !== null) {
      const own = this.ownVelocityEstimate;
      const ownAlong = own.x * Math.cos(courseRad) + own.y * Math.sin(courseRad);
      const targetAlongSpeed = clamp(courseVelocity.x + ownAlong, 0, c.maxSpeedMps);
      this.leadPaceMps ??= targetAlongSpeed;
      this.leadPaceMps += (1 - Math.exp(-this.stepS / 0.48)) * (targetAlongSpeed - this.leadPaceMps);
      pace = { leadMps: this.leadPaceMps, ownMps: Math.max(0, own.x * cos + own.y * sin),
        ownLateralMps: -own.x * sin + own.y * cos,
        speedPerPercent: pwmGain * commandScale, commandDeadband };
    } else this.leadPaceMps = null;
    const result = super.update({ now, telemetry: t, connected, followReference: {
      allowFarCatchup: useFormation && confirmed && !limitedRecovery && this.targetCourseDeg !== null
        && u.fresh === true && u.measurementStatus === 'trusted' && ageS <= 0.25,
      bearingDeg: operatingBearingDeg, angleToleranceDeg: settings.sideAngleToleranceDeg, coverageDeg,
      distanceM: settings.sideDistanceM, maxSpeedMps: speedLimit,
      positionGain: this.options.position_gain, uncertaintyM,
      relativeBodyM: currentBody, relativeVelocityBodyMps,
      coursePosition, courseVelocity, courseErrorDeg, useZone: sectorMode,
      fittedSurge: this.surgeFeedback ? this.estimatedOwnSurgeMps : null,
      beamPaceMps: sectorMode && zoneLead && filteredUsb && u.controlSource === 'smoothed'
        && finite(this.zoneMotion?.paceSince) && centerAt - this.zoneMotion.paceSince >= this.options.motion_window_ms
        ? this.zoneMotion.paceMps : null,
      zoneSurgeMps: sectorMode ? this.zoneMotion?.u ?? this.estimatedOwnSurgeMps : null,
      zoneLead: sectorMode && zoneLead ? { x: zoneLead.x*cos + zoneLead.y*sin, y: -zoneLead.x*sin + zoneLead.y*cos } : null,
      ...(useFormation ? { pace, alongAcceleration, targetAlong, targetAcross, capturingSide: this.capturingSide,
        formationTurnRadS: this.capturingSide || !confirmed ? 0 : this.courseRateDegS * RAD } : {}),
    } });
    if (!result.safe) return this.neutral(result.reason, base, false);
    if (this.precision && t.sideNavigation && t.sidePropulsion && t.sideFrames) {
      const precision = this.precision.command({
        now, dt: this.stepS, yawDeg: t.attitude.yaw, yawRateDegS: preflight.measuredYawRateDegS,
        frames: t.sideFrames, navigation: t.sideNavigation, motorDemand: t.sidePropulsion,
        canDrive: confirmed && !result.brakingActive && result.reason === 'side_tracking',
        referenceBearing: operatingBearingDeg, distanceM: settings.sideDistanceM,
        distanceFloorM: c.safetyDistanceM + uncertaintyM,
        toleranceDeg: settings.sideAngleToleranceDeg, courseDeg: this.targetCourseDeg ?? t.attitude.yaw,
        throttleMax: Math.min(c.relativeThrottleLimitPercent,
          speedLimit / c.maxSpeedMps * c.relativeThrottleLimitPercent),
        steeringMax: c.relativeSteeringLimitDeg, speedMax: speedLimit,
      });
      if (precision) Object.assign(result, precision);
    } else this.precision?.reset();
    if (limitedRecovery && result.reason === 'side_tracking') {
      result.status = 'recovering';
      result.reason = 'side_reacquiring';
      result.throttlePercent = Math.min(result.throttlePercent, c.prediction.max_throttle_percent ?? 15, 15);
    }
    const bearingErrorDeg = normalizeAngleDeg(bearingDeg - settings.desiredBearingDeg);
    const angleWithinTolerance = Math.abs(bearingErrorDeg) <= settings.sideAngleToleranceDeg;
    const alongErrorM = coursePosition.x - (useZone ? targetAlong : nominalAlong);
    const crossErrorM = coursePosition.y - nominalAcross;
    const crossToleranceDeg = useZone ? SIDE_FOLLOW_DEFAULTS.angle_tolerance_deg : settings.sideAngleToleranceDeg;
    const positionToleranceM = Math.max(0.15, settings.sideDistanceM * Math.sin(crossToleranceDeg * RAD));
    const alongLocked = useZone ? Math.abs(coursePosition.x) <= sectorAlongM : Math.abs(alongErrorM) <= positionToleranceM;
    return { ...base, ...result, ...settings, operatingBearingDeg, bearingErrorDeg,
      slewToNeutral: slewToNeutral && ['side_tracking', 'side_reacquiring'].includes(result.reason),
      angleWithinTolerance,
      ...(useFormation ? { sideFormation: { alongErrorM, crossErrorM, alongRelativeSpeedMps: courseVelocity.x,
        ...(useZone ? { freeAlongM, sectorAlongM, alongOffsetM: coursePosition.x } : {}),
        targetAlongAccelerationMps2: leadAcceleration ? alongAcceleration : null, capturingSide: this.capturingSide,
        ...(sectorMode ? { effectiveSide:operatingBearingDeg>0?'left':'right' } : {}),
        zoneLead, zoneSpeed: this.zoneMotion?.u, targetCourseRateDegS: this.courseRateDegS, ownModelSpeedMps: this.estimatedOwnSurgeMps,
        targetPaceMps: pace?.leadMps ?? null, commandedPaceMps: result.calibratedPaceMps ?? null,
        locked: confirmed && !this.capturingSide && result.reason === 'side_tracking' && alongLocked
          && Math.abs(crossErrorM) <= positionToleranceM
          && angleWithinTolerance } } : {}),
      trackingMethod: 'traditional', followMode: this.followMode,
      relativeVelocityNedMps: { ...relativeVelocity }, estimatedTargetCourseDeg: this.targetCourseDeg, targetVelocityNedMps: null };
  }
}
