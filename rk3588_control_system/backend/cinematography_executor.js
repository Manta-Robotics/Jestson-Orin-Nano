// UWB provides a vessel-to-tag range and bearing. Keep only the swimmer-to-boat
// offset in north/east axes; neither motion control nor the policy needs a GNSS fix.
import { UwbFollowController, normalizeAngleDeg } from './uwb_follow.js';
import { uwbObservationQuarantined, uwbMeasurementUntrusted } from './uwb_quality.js';
import { RearFollowObserver } from './uwb_rear_follow.js';
import { StationCoordinator } from './cinematography_coordination.js';
import { advanceStation, rearGoal } from './cinematography_drive.js';
import { IntermittentUwbFollow } from './uwb_target_prediction.js';
import { TraditionalManualPropulsion } from './traditional_manual_propulsion.js';
import { surgeModel } from './uwb_surge_model.js';

const RAD = Math.PI / 180;
// Physical exclusion distance. Independent of the rear controller's virtual stand-off.
const MIN_RANGE_M = 0.5;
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
  constructor(followConfig = {}, manual = {}, { coordinationEnabled = false, axis } = {}) {
    this.follow = new UwbFollowController({ ...followConfig, execution_mode: 'relative_imu', manual_propulsion: 'single_side' });
    this.config = this.follow.config;
    this.governor = new IntermittentUwbFollow(followConfig.prediction, followConfig);
    this.propulsion = new TraditionalManualPropulsion(manual);
    // The follower observes the virtual waypoint. This independent observer sees only the real target.
    this.coordinator = coordinationEnabled ? new StationCoordinator(RearFollowObserver, this.config, axis) : null;
    this.reset();
  }

  reset() {
    this.coordinator?.reset();
    this.positionSource = null;
    this.reference = null;
    this.intentId = null;
    this.mode = null;
    this.tagId = null;
    this.beaconMeasurementAt = null;
    this.lastRange = null;
    this.lastMeasurement = null;
    this.lastTick = null;
    this.follow.reset();
    this.governor.reset();
    this.propulsion.reset();
    this.holdingDistance = false;
  }

  bindStartingBeacon({now, telemetry, connected}) {
    if (telemetry?.positionSource !== 'uwb') return false;
    const state = this.preflight({now, telemetry, connected});
    if (!state.safe || state.tagId == null || uwbMeasurementUntrusted(telemetry.uwb)) return false;
    this.tagId ??= state.tagId;
    this.beaconMeasurementAt = state.measurementAt;
    return true;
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
    if ((this.lastMeasurement && measurementAt < this.lastMeasurement.at) ||
        (this.beaconMeasurementAt !== null && measurementAt < this.beaconMeasurementAt))
      return { safe: false, reason: 'uwb_clock_reversed' };
    const sensors = u.sensors || [];
    const selected = sensors.filter(s => !u.activeReceiverIds?.length || u.activeReceiverIds.includes(s.receiverId));
    if (u.measurementStatus !== undefined && !['trusted', 'legacy'].includes(u.measurementStatus)
      || selected.some(s => s.valid === false || uwbObservationQuarantined(s))) {
      return { safe: false, reason: 'uwb_untrusted' };
    }
    const tagIds = [...new Set(selected.map(s => s.tagId).filter(id => id != null))];
    if ((this.beaconMeasurementAt !== null && tagIds.length !== 1) || tagIds.length > 1 || (this.tagId !== null && tagIds.length && tagIds[0] !== this.tagId)) {
      return { safe: false, reason: 'target_identity_changed' };
    }
    if (this.coordinator && telemetry.positionSource === 'uwb' &&
        (tagIds.length !== 1 || selected.some(sensor => sensor.tagId == null)
          || uwbMeasurementUntrusted(u) || uwbObservationQuarantined(u))) {
      return { safe: false, reason: 'uwb_measurement_untrusted' };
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
    for (const sensor of sensors) {
      include(sensor.rawDistanceM, sensor.rawDistanceUpdatedAt);
      include(sensor.rawObservation?.distanceM, sensor.rawObservation?.at);
    }
    const releaseBuffer = this.holdingDistance ? RANGE_RESUME_BUFFER_M : 0;
    const holdingDistance = safetyRange <= minRange + uncertainty + releaseBuffer;
    const bearingDeg = Number.isFinite(u.followBearingDeg) ? u.followBearingDeg
      : normalizeAngleDeg(u.azimuthDeg * c.bearingSign * c.bearingScale + c.bearingOffsetDeg);
    const acquisitionYawDeg = t.yaw + t.yawRateDegS * (measurementAt - t.updatedAt) / 1000;
    const angle = (acquisitionYawDeg + bearingDeg) * RAD;
    return { safe: true, reason: holdingDistance ? 'holding_distance' : 'ready',
      holdingDistance, distanceM: u.distanceM, safetyRange, minRange, uncertainty,
      bearingDeg, acquisitionYawDeg, tagId: tagIds[0] ?? null, measurementAt,
      offset: this.lastMeasurement?.at === measurementAt ? this.lastMeasurement.offset
        : { north: -u.distanceM * Math.cos(angle), east: -u.distanceM * Math.sin(angle) } };
  }

  resetOutput(now) {
    this.follow.reset({ preserveRadioTarget: true });
    this.governor.reset();
    this.propulsion.reset(now);
  }

  stopDrive(now) {
    this.resetOutput(now);
    this.lastTick = null;
    this.lastRange = null;
    this.reference = null;
  }

  pauseDrive() {
    this.stopDrive();
    // Loss of acquisition retires old motion estimates, not the tag binding or policy ID.
    this.coordinator?.reset(true);
  }

  trackApplied(applied, now) {
    if (applied.reverseBlocked) this.stopDrive(now);
  }

  neutral(reason) {
    this.pauseDrive();
    return { safe: false, reason, throttlePercent: 0, steeringDegrees: 0, forwardSpeedMps: 0, yawRateDegS: 0,
      gimbalYawResidualDegS: 0, gimbalPitchResidualDegS: 0 };
  }

  step({ now = Date.now(), telemetry = {}, connected = false, decision, decisionAt, gimbalFeedback } = {}) {
    const state = this.preflight({ now, telemetry, connected });
    if (!state.safe) return this.neutral(state.reason);
    if (telemetry.armed !== true || String(telemetry.flightMode || '').toUpperCase() !== 'MANUAL') {
      return this.neutral(telemetry.armed === true ? 'manual_required' : 'armed_required');
    }
    if (!fresh(decisionAt, now, CINEMA_DECISION_TIMEOUT_MS) || !validDecision(decision)) {
      return this.neutral('decision_unavailable');
    }
    if (this.lastTick !== null && now < this.lastTick) return this.neutral('control_clock_reversed');
    const source = telemetry.positionSource;
    if (this.positionSource !== null && source !== this.positionSource) return this.neutral('position_source_changed');
    this.positionSource = source;
    const coordinator = source === 'uwb' ? this.coordinator : null;
    const raw = decision;
    const previous = coordinator?.intent;
    if (coordinator) {
      const validPan = gimbalFeedback?.checksumValid === true && gimbalFeedback.attitudeValid !== false
        && Number.isFinite(gimbalFeedback.updatedAt) && Number.isFinite(gimbalFeedback.yawDeg);
      coordinator.observe(now, state, telemetry.attitude, validPan ? gimbalFeedback.yawDeg : null,
        validPan ? now - gimbalFeedback.updatedAt : null, raw);
      decision = coordinator.request(raw);
      if (!decision) return this.neutral('intent_invalid');
    }
    const result = this.executeStation({ now, telemetry, connected, decision, decisionAt, state, coordinator });
    if (!coordinator) return result;
    if (!result.safe) {
      coordinator.intent = previous;
      return result;
    }
    return { ...result, originalMode: raw.mode, intentId: raw.intentId,
      executedIntent: decision.mode, coordination: coordinator.audit };
  }

  executeStation({ now, telemetry, connected, decision, decisionAt, state, coordinator }) {
    if (this.intentId !== null && (decision.intentId < this.intentId
      || (decision.intentId === this.intentId && decision.mode !== this.mode))) return this.neutral('intent_invalid');
    this.tagId ??= state.tagId;
    this.holdingDistance = state.holdingDistance;
    const c = this.config;
    const tickMs = this.lastTick === null ? 0 : now - this.lastTick;
    const dt = tickMs / 1000;
    this.lastTick = now;
    const newIntent = decision.intentId !== this.intentId;
    // Position samples, policy observations and the actuator heartbeat have
    // independent clocks. A repeated position can still carry fresher IMU data.
    const previous = this.lastMeasurement;
    const sampleMs = previous ? state.measurementAt - previous.at : 0;
    const timing = { measurementAdvanced: !previous || sampleMs > 0,
      measurementDtMs: previous ? sampleMs : null, measurementAgeMs: now - state.measurementAt,
      decisionAgeMs: now - decisionAt, controlDtMs: tickMs };
    this.lastMeasurement = { at: state.measurementAt, offset: state.offset };
    const base = { safe: true, originalMode: decision.mode, intentId: decision.intentId,
      distanceM: state.distanceM, bearingDeg: state.bearingDeg, measurementAt: state.measurementAt,
      actualOffsetNE: state.offset, gimbalYawResidualDegS: decision.yawDps,
      gimbalPitchResidualDegS: decision.pitchDps };
    const stop = (gate, keepStation = false) => {
      if (keepStation) this.resetOutput(now);
      else this.stopDrive(now);
      return { ...base, reason: gate, executedMode: 'stop', throttlePercent: 0, steeringDegrees: 0,
        forwardSpeedMps: 0, yawRateDegS: 0, referenceOffsetNE: this.reference,
        headingErrorDeg: base.goal?.bearingDeg ?? 0, drive: { gate, arcActive: false, timing } };
    };
    // Do not integrate a new MOVE from a stale hold station after a takeover.
    if (coordinator && newIntent && this.mode === 'relative_hold' && decision.mode === 'move')
      this.reference = { ...state.offset };
    this.intentId = decision.intentId;
    this.mode = decision.mode;
    if (state.holdingDistance) return stop('holding_distance');
    if (decision.mode === 'world_hold') return stop('stop');
    // In coordinated UWB mode a zero increment retains the existing station.
    // A stationary first request latches the current offset, just like a hold.
    // Do not exit before the measured range recovery check.
    if (!coordinator && decision.mode === 'move' &&
        decision.radialMps === 0 && decision.tangentialMps === 0) return stop('stop');

    if (!this.reference || (newIntent && decision.mode === 'relative_hold')) {
      this.reference = { ...state.offset };
    } else if (decision.mode === 'move' && dt > 0 && (decision.radialMps || decision.tangentialMps)) {
      this.reference = advanceStation(this.reference, decision, dt);
    }

    // Clearance is always measured to the actual subject, never to the PPO endpoint.
    let rangeRate = this.lastRange?.rate ?? 0;
    let guardRate = this.lastRange?.guardRate ?? 0;
    if (this.lastRange && state.measurementAt > this.lastRange.at) {
      const elapsed = (state.measurementAt - this.lastRange.at) / 1000;
      const observedRate = (state.distanceM - this.lastRange.m) / elapsed;
      const alpha = 1 - (1 - c.targetSpeedAlpha) ** (elapsed / 0.1);
      const limited = clamp(observedRate, -c.maxSpeedMps, c.maxSpeedMps);
      const valid = elapsed * 1000 <= c.uwbTimeoutMs;
      rangeRate = valid ? rangeRate + alpha * (limited - rangeRate) : 0;
      // Preserve the original per-packet safety envelope even when sample
      // spacing changes. Either estimate can reduce clearance, never enlarge it.
      guardRate = valid ? guardRate + c.targetSpeedAlpha * (limited - guardRate) : 0;
    }
    if (!this.lastRange || state.measurementAt > this.lastRange.at) {
      this.lastRange = { m: state.distanceM, at: state.measurementAt, rate: rangeRate, guardRate };
    }
    const stopAccel = Math.max(0.05, c.prediction.braking_deceleration_mps2 ?? 0.3);
    const latencyS = (now - state.measurementAt) / 1000 + c.uwbTimeoutMs / 1000;
    base.rangeRateMps = rangeRate;
    const closure = Math.max(0, -rangeRate, -guardRate);
    const freeRange = state.safetyRange - state.minRange - state.uncertainty - closure * latencyS
      - closure ** 2 / (2 * stopAccel);
    // Only the effective endpoint goes to the boundary checks and the rear controller.
    const station = coordinator ? coordinator.station(this.reference, state, rearGoal) : this.reference;
    const radius = Math.hypot(station.north, station.east);
    if (!Number.isFinite(radius) || !Number.isFinite(freeRange)) return this.neutral('invalid_reference');
    if (decision.mode === 'move' && ((decision.radialMps < 0 && radius < state.minRange + state.uncertainty)
      || (decision.radialMps > 0 && radius > MAX_RANGE_M)))
      return stop('range_boundary');
    if (coordinator) this.reference = coordinator.nextReference(this.reference);
    if (freeRange <= 0) return stop('braking_margin', true);

    const goal = rearGoal(station, state.offset, state.acquisitionYawDeg, c.followingDistanceM);
    base.goal = goal;
    if (!Number.isFinite(goal.bearingDeg) || !Number.isFinite(goal.distanceM))
      return this.neutral('invalid_reference');
    if (goal.errorM === 0) return stop('stationary', true);
    if (Math.abs(goal.bearingDeg) >= 180 - c.bearingDeadbandDeg) return stop('ambiguous_turn', true);

    // Local view only. Preserve raw safety ranges, tag identity and capture time.
    // The rear controller accepts an already calibrated body bearing.
    const uwb = { ...telemetry.uwb, distanceM: goal.distanceM, followBearingDeg: goal.bearingDeg };
    if (coordinator) Object.assign(coordinator.audit, { pdDistanceM: goal.distanceM, pdBearingDeg: goal.bearingDeg });
    // The virtual target may rotate around a nearby tag without closing range.
    // Limit the reference before generating thrust. Keep the independent veto below.
    // Only the onboard same-packet forward feedback permits the new branch.
    const fb = telemetry.surgeFeedback;
    const verified = Boolean(coordinator) && fresh(fb?.at, now, surgeModel.maxAgeMs)
      && Number.isFinite(fb.duty) && fb.duty >= 0 && fb.duty <= 1
      && Number.isFinite(fb.steadyMps) && fb.steadyMps === fb.duty * surgeModel.fullMps;
    const budget = Math.max(0, freeRange - RANGE_RESUME_BUFFER_M);
    const reaction = Math.max(latencyS + dt, 0.6 + timing.measurementAgeMs / 1000);
    const av = stopAccel * reaction;
    const speedCap = Math.sqrt(av ** 2 + 2 * stopAccel * budget) - av;
    const turnLimit = verified ? { speedMps: speedCap, fullMps: surgeModel.fullMps } : null;
    const result = this.follow.update({ now, connected, telemetry: { ...telemetry, uwb, cinemaTurnLimit: turnLimit } });
    if (!result.safe) return this.neutral(result.reason);
    if (result.pausePropulsion) return stop(result.reason, true);
    if (!result.relativeImuControl || !Number.isFinite(result.throttlePercent) || !Number.isFinite(result.steeringDegrees))
      return this.neutral('invalid_rear_output');
    const held = result.reason === 'holding_distance';
    const arcActive = !held && !!(result.bearingTurn || result.frontTurn?.active || result.arc?.active);
    // Never let loss of the drive sample restore an unrestricted turn.
    if (coordinator && result.bearingTurn && !held && !verified) return stop('turn_feedback_unavailable', true);
    // Check the actual capped request as well as the measured drive proxy.
    // Neither available range nor a feedback estimate sets a thrust floor.
    const turnSpeed = result.bearingTurn?.speedReferenceMps ?? result.frontTurn?.speedReferenceMps ?? 0;
    const checkedSpeed = result.bearingTurn && verified ? Math.max(turnSpeed, fb.steadyMps) : turnSpeed;
    const need = RANGE_RESUME_BUFFER_M + checkedSpeed * latencyS + checkedSpeed ** 2 / (2 * stopAccel);
    if (coordinator && arcActive) Object.assign(coordinator.audit, {
      freeRangeM: freeRange, requiredM: need, closureMps: closure, feedbackValid: verified,
      nominalTurnMps: result.bearingTurn?.nominalSpeedMps ?? turnSpeed,
      turnReferenceMps: turnSpeed, checkedSpeedMps: checkedSpeed,
      turnThrottleCapPercent: result.bearingTurn?.throttleCapPercent ?? null
    });
    if (arcActive && (!Number.isFinite(need) || checkedSpeed < 0 || freeRange <= need))
      return stop('braking_margin', true);
    return { ...result, ...base, reason: held ? result.reason : decision.mode, executedMode: held ? 'stop' : decision.mode,
      referenceOffsetNE: { ...this.reference }, headingErrorDeg: goal.bearingDeg,
      drive: { gate: result.reason, arcActive, timing, freeRangeM: freeRange,
        controller: 'rear', errorM: goal.errorM, targetBearingDeg: goal.bearingDeg,
        targetDistanceM: goal.distanceM, planner: result.planner ?? 'rear' } };
  }
}

// Output is a rate demand to the existing jerk-limited A8 write loop. Full-frame
// pixel axes are right/down, whereas policy pitch is positive up.
export function composeCinemaGimbalRate({ now = Date.now(), base, execution, beaconOnly = false, feedback, axis = {}, beacon = {}, limits = {} } = {}) {
  const zero = { x: 0, y: 0, stale: true, gated: true, dryRun: Boolean(base?.dryRun) };
  if ((beaconOnly ? execution != null || base?.gated : !execution?.safe) || !base || base.dryRun || base.stale) return { ...zero, reason: base?.reason || execution?.reason || 'target_unavailable' };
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
  const yawBias = beaconOnly ? 0 : execution.gimbalYawResidualDegS;
  const pitchBias = beaconOnly ? 0 : execution.gimbalPitchResidualDegS;
  if (![x, y, yawBias, pitchBias].every(Number.isFinite))
    return { ...zero, reason: 'gimbal_rate_invalid' };
  x = clamp(x + Math.sign(axis.yaw_sign ?? 1) * yawBias, -maxX, maxX);
  y = clamp(y - Math.sign(axis.pitch_sign ?? 1) * pitchBias, -maxY, maxY);
  if ((x < 0 && feedback.yawDeg <= limits.yawMinDeg) || (x > 0 && feedback.yawDeg >= limits.yawMaxDeg)) x = 0;
  if ((y < 0 && feedback.pitchDeg <= limits.pitchMinDeg) || (y > 0 && feedback.pitchDeg >= limits.pitchMaxDeg)) y = 0;
  return { x, y, gated: false, stale: false, dryRun: false, reason: 'tracking' };
}
