// UWB provides a vessel-to-tag range and bearing. Keep only the swimmer-to-boat
// offset in north/east axes; neither motion control nor the policy needs a GNSS fix.
import { UwbFollowController, normalizeAngleDeg } from './uwb_follow.js';
import { uwbObservationQuarantined } from './uwb_quality.js';
import { CinematographyDrive } from './cinematography_drive.js';

const RAD = Math.PI / 180;
const MIN_RANGE_M = 3;
const RANGE_RESUME_BUFFER_M = 0.15;
const MAX_RANGE_M = 9;
export const CINEMA_DECISION_TIMEOUT_MS = 1000;
const modes = new Set(['move', 'relative_hold', 'world_hold']);
const clamp = (v, low, high) => Math.min(high, Math.max(low, v));
const fresh = (at, now, limit) => Number.isFinite(at) && at > 0 && at <= now && now - at <= limit;

function validDecision(d) {
  return d && modes.has(d.mode) && Number.isSafeInteger(d.intentId) && d.intentId >= 0
    && ['continue', 'reselect'].includes(d.event)
    && [d.radialMps, d.tangentialMps].every(v => Number.isFinite(v) && Math.abs(v) <= 1.20001)
    && [d.yawDps, d.pitchDps].every(v => Number.isFinite(v) && Math.abs(v) <= 2.00001)
    && (d.mode === 'move' || (d.radialMps === 0 && d.tangentialMps === 0));
}

export class CinematographyExecutor {
  constructor(followConfig = {}, manual = {}) {
    this.follow = new UwbFollowController({ ...followConfig, execution_mode: 'relative_imu' });
    this.config = this.follow.config;
    this.drive = new CinematographyDrive(this.follow, manual);
    this.reset();
  }

  reset() {
    this.reference = null;
    this.intentId = null;
    this.mode = null;
    this.tagId = null;
    this.lastRange = null;
    this.lastMeasurement = null;
    this.lastTick = null;
    this.drive.reset();
    this.panSide = 0;
    this.holdingDistance = false;
  }

  preflight({ now = Date.now(), telemetry = {}, connected = false } = {}) {
    const c = this.config;
    const u = telemetry.uwb || {};
    // Older bridges used updatedAt for acquisition. On modern bridges a missing
    // measurement time must never fall back to the heartbeat.
    const legacyClock = !Object.hasOwn(u, 'measurementUpdatedAt');
    const measurementAt = legacyClock ? u.updatedAt : u.measurementUpdatedAt;
    if (!connected) return { safe: false, reason: 'pixhawk_offline' };
    if (!fresh(measurementAt, now, c.uwbTimeoutMs) || u.online !== true || u.fresh !== true
      || !Number.isFinite(u.distanceM) || u.distanceM <= 0 || !Number.isFinite(u.azimuthDeg)
      || Math.abs(u.azimuthDeg) > 180) return { safe: false, reason: telemetry.positionSource === 'stereo' ? 'stereo_unavailable' : 'uwb_stale' };
    if (this.lastMeasurement && measurementAt < this.lastMeasurement.at) return { safe: false, reason: 'uwb_clock_reversed' };
    const sensors = u.sensors || [];
    const selected = sensors.filter(s => !u.activeReceiverIds?.length || u.activeReceiverIds.includes(s.receiverId));
    if (u.measurementStatus !== undefined && !['trusted', 'legacy'].includes(u.measurementStatus)
      || selected.some(s => s.valid === false || uwbObservationQuarantined(s))) {
      return { safe: false, reason: 'uwb_untrusted' };
    }
    const tagIds = [...new Set(selected.map(s => s.tagId).filter(id => id != null))];
    if (tagIds.length > 1 || (this.tagId !== null && tagIds.length && tagIds[0] !== this.tagId)) {
      return { safe: false, reason: 'target_identity_changed' };
    }
    const t = telemetry.attitude;
    if (!fresh(t?.updatedAt, now, c.navigationTimeoutMs) || !Number.isFinite(t.yaw)
      || !Number.isFinite(t.yawRateDegS)) return { safe: false, reason: 'imu_stale' };
    if (telemetry.pilotSteering?.ready !== true || ![0, 1, 2, 3].includes(telemetry.pilotSteering.type))
      return { safe: false, reason: 'pilot_steering_not_ready' };
    const minRange = Math.max(MIN_RANGE_M, c.safetyDistanceM);
    const uncertainty = Math.max(c.prediction.measurement_noise_m ?? 0.12,
      ...selected.map(s => Number.isFinite(s.filterUncertaintyM) ? s.filterUncertaintyM : 0));
    const rawAt = u.rawDistanceUpdatedAt ?? (legacyClock ? u.updatedAt : null);
    // Raw/fused distances can reduce clearance but never replace the measured
    // position in the PPO observation or the station error.
    let safetyRange = u.distanceM;
    const include = (distance, at) => {
      if (Number.isFinite(distance) && distance >= 0 && fresh(at, now, c.uwbTimeoutMs)) {
        safetyRange = Math.min(safetyRange, distance);
      }
    };
    include(u.fusedSafetyDistanceM, u.fusedSafetyUpdatedAt);
    include(u.rawDistanceM, rawAt);
    for (const sensor of sensors) include(sensor.rawDistanceM, sensor.rawDistanceUpdatedAt);
    const releaseBuffer = this.holdingDistance ? RANGE_RESUME_BUFFER_M : 0;
    const holdingDistance = safetyRange <= minRange + uncertainty + releaseBuffer;
    const bearingDeg = Number.isFinite(u.followBearingDeg) ? u.followBearingDeg
      : normalizeAngleDeg(u.azimuthDeg * c.bearingSign * c.bearingScale + c.bearingOffsetDeg);
    const acquisitionYawDeg = t.yaw + t.yawRateDegS * (measurementAt - t.updatedAt) / 1000;
    const angle = (acquisitionYawDeg + bearingDeg) * RAD;
    return { safe: true, reason: holdingDistance ? 'holding_distance' : 'ready',
      holdingDistance, distanceM: u.distanceM, safetyRange, minRange, uncertainty,
      bearingDeg, tagId: tagIds[0] ?? null, measurementAt,
      offset: this.lastMeasurement?.at === measurementAt ? this.lastMeasurement.offset
        : { north: -u.distanceM * Math.cos(angle), east: -u.distanceM * Math.sin(angle) } };
  }

  stopDrive(now) {
    this.drive.reset(now);
    this.lastTick = null;
    this.lastRange = null;
    this.reference = null;
    this.panSide = 0;
    // Keep the last timestamp and identity for integrity checks across a hold.
    if (this.lastMeasurement) {
      this.lastMeasurement.velocity = { north: 0, east: 0 };
      this.lastMeasurement.instant = null;
    }
  }

  trackApplied(applied, now) {
    if (applied.reverseBlocked) this.stopDrive(now);
  }

  neutral(reason) {
    this.stopDrive();
    return { safe: false, reason, throttlePercent: 0, steeringDegrees: 0, forwardSpeedMps: 0, yawRateDegS: 0,
      gimbalYawResidualDegS: 0, gimbalPitchResidualDegS: 0 };
  }

  step({ now = Date.now(), telemetry = {}, connected = false, decision, decisionAt, gimbalYawDeg } = {}) {
    const state = this.preflight({ now, telemetry, connected });
    if (!state.safe) return this.neutral(state.reason);
    if (telemetry.armed !== true || String(telemetry.flightMode || '').toUpperCase() !== 'MANUAL') {
      return this.neutral(telemetry.armed === true ? 'manual_required' : 'armed_required');
    }
    if (!fresh(decisionAt, now, CINEMA_DECISION_TIMEOUT_MS) || !validDecision(decision)) {
      return this.neutral('decision_unavailable');
    }
    if (this.intentId !== null && (decision.intentId < this.intentId
      || (decision.intentId === this.intentId && decision.mode !== this.mode))) return this.neutral('intent_invalid');
    this.tagId ??= state.tagId;
    this.holdingDistance = state.holdingDistance;
    const c = this.config;
    if (this.lastTick !== null && now < this.lastTick) return this.neutral('control_clock_reversed');
    const dt = this.lastTick === null ? 0 : clamp((now - this.lastTick) / 1000, 0, 0.2);
    this.lastTick = now;
    const newIntent = decision.intentId !== this.intentId;
    this.lastMeasurement = this.drive.observe(dt > 0 ? this.lastMeasurement : null, state.offset, state.measurementAt);
    // Only the two motion intents keep a reference. world_hold stops the boat in
    // place on this GNSS-free board instead of latching a relative station.
    const moveRequested = decision.mode === 'move' && Math.hypot(decision.radialMps, decision.tangentialMps) > 1e-6;
    const executedMode = state.holdingDistance || decision.mode === 'world_hold'
      || (decision.mode === 'move' && !moveRequested) ? 'stop' : decision.mode;
    if (executedMode !== 'stop' && (!this.reference || (newIntent && executedMode === 'relative_hold'))) {
      this.reference = { ...state.offset };
    }
    this.intentId = decision.intentId;
    this.mode = decision.mode;
    if (executedMode === 'stop') {
      this.stopDrive(now);
      const gate = state.holdingDistance ? 'holding_distance' : 'stop';
      return { safe: true, reason: gate, drive: { gate, arcActive: false }, throttlePercent: 0, steeringDegrees: 0,
        forwardSpeedMps: 0, yawRateDegS: 0, gimbalYawResidualDegS: decision.yawDps,
        gimbalPitchResidualDegS: decision.pitchDps, distanceM: state.distanceM,
        bearingDeg: state.bearingDeg, measurementAt: state.measurementAt,
        originalMode: decision.mode, executedMode,
        referenceOffsetNE: null, actualOffsetNE: state.offset, intentId: decision.intentId,
        headingErrorDeg: 0, rangeRateMps: this.lastRange?.rate ?? 0 };
    }

    let reason = executedMode;
    let rangeRate = this.lastRange?.rate ?? 0;
    if (this.lastRange && state.measurementAt > this.lastRange.at) {
      const elapsed = (state.measurementAt - this.lastRange.at) / 1000;
      const observedRate = (state.distanceM - this.lastRange.m) / elapsed;
      rangeRate = elapsed * 1000 <= c.uwbTimeoutMs
        ? rangeRate + c.targetSpeedAlpha * (clamp(observedRate, -c.maxSpeedMps, c.maxSpeedMps) - rangeRate) : 0;
    }
    if (!this.lastRange || state.measurementAt > this.lastRange.at) {
      this.lastRange = { m: state.distanceM, at: state.measurementAt, rate: rangeRate };
    }
    const stopAccel = Math.max(0.05, c.prediction.braking_deceleration_mps2 ?? 0.3);
    const latencyS = (now - state.measurementAt) / 1000 + c.uwbTimeoutMs / 1000;
    const outwardRate = Math.max(0, rangeRate);
    const recovering = state.distanceM + state.uncertainty + outwardRate * latencyS
      + outwardRate ** 2 / (2 * stopAccel) >= MAX_RANGE_M;

    let target = this.reference;
    let requestN = 0;
    let requestE = 0;
    if (recovering) {
      reason = 'recovering_range';
      // Only override the drive station. Preserve the original policy trajectory.
      const scale = (Math.min(state.distanceM, MAX_RANGE_M) - 1) / state.distanceM;
      target = { north: state.offset.north * scale, east: state.offset.east * scale };
    } else if (moveRequested && dt > 0) {
      const r = this.reference;
      // N/E azimuth increases clockwise. The learned tangential axis increases CCW.
      const radius = Math.hypot(r.north, r.east);
      const oldAngle = Math.atan2(r.east, r.north);
      const lag = Math.hypot(r.north - state.offset.north, r.east - state.offset.east);
      const advance = clamp(1 - lag / c.lookaheadMaxM, 0, 1);
      const dtRef = dt * advance;
      const minimum = Math.min(MAX_RANGE_M, state.minRange + state.uncertainty);
      const newRadius = clamp(radius + decision.radialMps * dtRef, minimum, MAX_RANGE_M);
      const angle = oldAngle - decision.tangentialMps * dtRef / Math.max(radius, minimum);
      this.reference = { north: newRadius * Math.cos(angle), east: newRadius * Math.sin(angle) };
      requestN = (this.reference.north - r.north) / dt;
      requestE = (this.reference.east - r.east) / dt;
      target = this.reference;
    }
    if (Number.isFinite(gimbalYawDeg)) {
      if (Math.abs(gimbalYawDeg) >= 120) this.panSide = Math.sign(gimbalYawDeg);
      else if (this.panSide * gimbalYawDeg <= 110) this.panSide = 0;
    } else this.panSide = 0;
    const panErrorDeg = this.panSide
      ? this.panSide * Math.max(c.bearingSlowdownDeg, Math.abs(gimbalYawDeg) - 100) : null;
    if (this.panSide) reason = 'gimbal_headroom';
    const closure = Math.max(0, -rangeRate);
    const freeRange = state.safetyRange - state.minRange - state.uncertainty - closure * latencyS
      - closure ** 2 / (2 * stopAccel);
    const reference = { offset: target, velocity: { north: requestN, east: requestE } };
    const control = this.drive.update({ now, dt, telemetry, connected, reference,
      measurement: this.lastMeasurement, panErrorDeg, moveRequested,
      safetyRange: state.safetyRange, freeRange, closure, latencyS, stopAccel, resumeBuffer: RANGE_RESUME_BUFFER_M });
    if (!control.safe) return this.neutral(control.reason);
    const stopped = ['braking_margin', 'turn_without_move', 'ambiguous_turn'].includes(control.drive.gate);
    return { ...control, reason, gimbalYawResidualDegS: decision.yawDps,
      gimbalPitchResidualDegS: decision.pitchDps, distanceM: state.distanceM, bearingDeg: state.bearingDeg,
      measurementAt: state.measurementAt, originalMode: decision.mode, executedMode: stopped ? 'stop' : executedMode,
      referenceOffsetNE: { ...target }, referenceVelocityNE: reference.velocity, actualOffsetNE: state.offset,
      measuredVelocityNE: this.lastMeasurement.velocity, intentId: decision.intentId, rangeRateMps: rangeRate };
  }
}

// Output is a rate demand to the existing jerk-limited A8 write loop. Full-frame
// pixel axes are right/down, whereas policy pitch is positive up.
export function composeCinemaGimbalRate({ now = Date.now(), base, execution, feedback, axis = {}, beacon = {}, limits = {} } = {}) {
  const zero = { x: 0, y: 0, stale: true, gated: true, dryRun: Boolean(base?.dryRun) };
  if (!execution?.safe || !base || base.dryRun || base.stale) return { ...zero, reason: base?.reason || execution?.reason || 'target_unavailable' };
  if (!fresh(feedback?.updatedAt, now, 300) || feedback.checksumValid !== true || feedback.attitudeValid === false
    || !Number.isFinite(feedback.yawDeg) || !Number.isFinite(feedback.pitchDeg)) return { ...zero, reason: 'gimbal_feedback_stale' };
  let x = base.x;
  let y = base.y;
  let maxX = axis.max_rate_dps ?? 40;
  let maxY = maxX;
  if (base.absoluteAngle) {
    maxX = Math.min(maxX, beacon.max_yaw_rate_dps ?? 25);
    maxY = Math.min(maxY, beacon.max_pitch_rate_dps ?? 20);
    // Keep the calibrated, mechanically bounded angle path. No wrapped shortcut
    // through an endpoint. The existing beacon interpolator limits the command steps.
    x = (base.commandYawDeg - feedback.yawDeg) * (beacon.yaw_gain ?? 2) * Math.sign(beacon.yaw_command_sign ?? 1);
    y = (base.commandPitchDeg - feedback.pitchDeg) * (beacon.pitch_gain ?? 2) * Math.sign(beacon.pitch_command_sign ?? 1);
  }
  if (![x, y, execution.gimbalYawResidualDegS, execution.gimbalPitchResidualDegS].every(Number.isFinite))
    return { ...zero, reason: 'gimbal_rate_invalid' };
  x = clamp(x + Math.sign(axis.yaw_sign ?? 1) * execution.gimbalYawResidualDegS, -maxX, maxX);
  y = clamp(y - Math.sign(axis.pitch_sign ?? 1) * execution.gimbalPitchResidualDegS, -maxY, maxY);
  if ((x < 0 && feedback.yawDeg <= limits.yawMinDeg) || (x > 0 && feedback.yawDeg >= limits.yawMaxDeg)) x = 0;
  if ((y < 0 && feedback.pitchDeg <= limits.pitchMinDeg) || (y > 0 && feedback.pitchDeg >= limits.pitchMaxDeg)) y = 0;
  return { x, y, gated: false, stale: false, dryRun: false, reason: 'tracking' };
}
