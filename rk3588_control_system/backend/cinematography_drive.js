import { TraditionalManualPropulsion } from './traditional_manual_propulsion.js';
import { minimumTurnThrottle } from './uwb_turn_propulsion.js';
import { normalizeAngleDeg } from './uwb_follow.js';

const RAD = Math.PI / 180;
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const ARC_MAX_MPS = 0.3;
const START_ASSIST_CUTOFF = 0.8;

// Separate state from UWB owners. The side-follow reference is a body-frame
// formation constraint, whereas PPO supplies a moving station in N/E metres.
export class CinematographyDrive {
  constructor(follow, manual = {}) {
    const c = this.config = follow.config;
    this.guidance = follow.traditionalFastGuidance;
    this.propulsion = new TraditionalManualPropulsion({
      ...manual,
      throttle_limit: Math.min(manual.throttle_limit ?? 100, c.relativeThrottleLimitPercent),
      steering_limit: Math.min(manual.steering_limit ?? 45, c.relativeSteeringLimitDeg),
      throttle_accel_percent_s: c.throttleAccelPercentS,
      throttle_decel_percent_s: c.throttleDecelPercentS,
      steering_slew_deg_s: c.steeringSlewDegS,
      maximum_dt_s: manual.maximum_dt_s ?? 0.2
    });
    this.reset();
  }

  reset(now) {
    this.cruise = 0;
    this.propulsion.reset(now);
  }

  // Both offsets are boat minus subject. Differentiate only real samples, never
  // the PPO station or a repeated frame. Speed is relative, not speed over ground.
  observe(previous, offset, at) {
    const c = this.config;
    const elapsed = previous ? at - previous.at : null;
    if (elapsed === 0) return previous;
    if (!(elapsed > 0 && elapsed <= c.uwbTimeoutMs)) {
      return { at, offset, velocity: { north: 0, east: 0 }, instant: null };
    }
    const dn = offset.north - previous.offset.north;
    const de = offset.east - previous.offset.east;
    const scale = Math.min(1000 / elapsed, c.maxSpeedMps / Math.max(Math.hypot(dn, de), 1e-6));
    const alpha = 1 - (1 - c.targetSpeedAlpha) ** (elapsed / 100);
    return { at, offset, instant: { north: dn * 1000 / elapsed, east: de * 1000 / elapsed },
      velocity: {
        north: previous.velocity.north * (1 - alpha) + dn * scale * alpha,
        east: previous.velocity.east * (1 - alpha) + de * scale * alpha
      }
    };
  }

  update({ now, dt, telemetry, connected, reference, measurement, panErrorDeg,
    moveRequested, safetyRange, freeRange, closure, latencyS, stopAccel, resumeBuffer }) {
    const c = this.config;
    const limiter = this.propulsion.limiter;
    const dn = reference.offset.north - measurement.offset.north;
    const de = reference.offset.east - measurement.offset.east;
    const errorM = Math.hypot(dn, de);
    const gain = c.rangeGain * Math.max(0, 1 - c.rangeDeadbandM / Math.max(errorM, 1e-6));
    const north = reference.velocity.north + gain * dn;
    const east = reference.velocity.east + gain * de;
    const speed = Math.hypot(north, east);
    const { yaw, yawRateDegS } = telemetry.attitude;
    const headingErrorDeg = panErrorDeg ?? (speed > 1e-6
      ? normalizeAngleDeg(Math.atan2(east, north) / RAD - yaw) : 0);
    const arc = panErrorDeg != null || Math.abs(headingErrorDeg) >= c.bearingStopDeg;
    const stop = (gate) => {
      this.reset(now);
      return { safe: true, throttlePercent: 0, steeringDegrees: 0, forwardSpeedMps: 0,
        yawRateDegS: 0, headingErrorDeg, drive: { gate, arcActive: false, freeRangeM: freeRange } };
    };
    if (!Number.isFinite(speed) || !Number.isFinite(headingErrorDeg) || !Number.isFinite(freeRange)) {
      return { ...stop('invalid_reference'), safe: false, reason: 'invalid_reference' };
    }
    if (speed <= 1e-6) return stop('stationary');
    if (arc && !moveRequested) return stop('turn_without_move');
    // A station straight astern gives no reliable choice of turn direction.
    if (Math.abs(headingErrorDeg) >= 180 - c.bearingDeadbandDeg) return stop('ambiguous_turn');
    // Reserve latency and stopping distance even when currently stationary.
    const available = freeRange - (arc ? resumeBuffer : 0);
    const brakingSpeed = Math.sqrt((stopAccel * latencyS) ** 2 + 2 * stopAccel * Math.max(0, available))
      - stopAccel * latencyS;
    const maxSpeed = c.commissioningMode ? Math.min(c.commissioningSpeedMps, c.maxSpeedMps) : c.maxSpeedMps;
    const arcSpeed = Math.min(ARC_MAX_MPS, c.arcFollow.max_speed_mps, maxSpeed, speed);
    if (available <= 0 || (arc && brakingSpeed < arcSpeed)) return stop('braking_margin');
    const limitMps = Math.min(maxSpeed, brakingSpeed, arc ? arcSpeed : Infinity);
    const guide = this.guidance.command({ headingErrorDeg, measuredYawRateDegS: yawRateDegS,
      forwardSpeedMps: Math.min(speed, limitMps), maximumYawRateDegS: c.maxYawRateDegS });
    // At 90 degrees the target vector is lateral. An approved forward arc
    // controls surge along the bow, without applying cosine slowdown twice.
    const forward = arc ? arcSpeed : guide.forwardSpeedMps;
    const measured = measurement.velocity;
    const alongBow = v => v.north * Math.cos(yaw * RAD) + v.east * Math.sin(yaw * RAD);
    const progress = arc ? alongBow(measured)
      : (measured.north * north + measured.east * east) / speed;
    const error = forward - progress;
    const scale = c.relativeThrottleLimitPercent / c.maxSpeedMps;
    const turn = Math.abs(headingErrorDeg) <= c.bearingDeadbandDeg ? 0 : guide.desiredYawRateDegS;
    // Reuse rear-follow's effective-thrust floor only when starting a turn.
    // Require two samples. Either raw or filtered progress can veto the boost;
    // the available stopping distance must cover even its higher nominal thrust.
    let startFloor = 0;
    if (arc && c.arcFollow.enabled && turn * headingErrorDeg > 0 && measurement.instant
      && now - measurement.at <= Math.min(c.uwbTimeoutMs, 200)
      && Math.max(progress, alongBow(measurement.instant), closure) < START_ASSIST_CUTOFF * forward) {
      const floor = minimumTurnThrottle(c, { distanceM: safetyRange, desiredSpeedMps: forward });
      if (floor <= Math.min(brakingSpeed, maxSpeed) * scale && floor <= limiter.throttleLimit) startFloor = floor;
    }
    const ceiling = Math.min(limiter.throttleLimit, Math.max(limitMps * scale, startFloor));
    // Rear-follow relative-speed PI with applied-thrust anti-windup. Unlike a
    // range-only follower, progress is projected along the requested motion.
    const p = 2 * scale * error;
    const next = clamp(this.cruise + 0.4 * scale * error * dt, 0, ceiling);
    if (!((next + p > ceiling && error > 0) || (next + p < 0 && error < 0))) this.cruise = next;
    const throttle = clamp(this.cruise + p, startFloor, ceiling);
    if (!(throttle > 0)) return stop('coasting');
    const bound = throttle * limiter.config.steeringShare * limiter.steeringSpan / limiter.throttleSpan;
    const steering = clamp(turn / c.maxYawRateDegS * c.relativeSteeringLimitDeg, -bound, bound);
    // Avoid a straight surge while BOTH motors hit their acceleration limit
    // at arc entry. Fit the differential to the faster motor's reachable value.
    let ramp = 1;
    if (arc && steering !== 0) {
      const fast = steering > 0 ? limiter.motors.left : limiter.motors.right;
      const reachable = fast + limiter.config.throttleAccelPerS * Math.min(dt, limiter.config.maximumDtS);
      ramp = Math.min(1, reachable / (throttle + Math.abs(steering) * limiter.throttleSpan / limiter.steeringSpan));
    }
    if (!dt) this.reset(now);
    const output = this.propulsion.update({ now, telemetry, connected,
      result: { safe: true, reason: 'tracking', throttlePercent: throttle * ramp, steeringDegrees: steering * ramp } });
    if (!output.safe) return { ...stop(output.reason), safe: false, reason: output.reason };
    // An abrupt reduction of clearance or a straight-to-arc transition takes
    // priority over normal deceleration slew. Keep motor state in sync.
    if (output.throttle > ceiling) {
      const ratio = ceiling / output.throttle;
      output.throttle = ceiling;
      output.steering *= ratio;
      limiter.motors.left *= ratio;
      limiter.motors.right *= ratio;
      limiter.turnCommand *= ratio;
      limiter.output = { throttle: output.throttle, steering: output.steering };
    }
    // A temporary starting floor must never turn into learned cruising thrust.
    this.cruise = startFloor > 0 ? 0 : clamp(this.cruise + (output.throttle - this.cruise - p) * dt, 0,
      error < 0 ? output.throttle : ceiling);
    return { safe: true, throttlePercent: output.throttle, steeringDegrees: output.steering,
      forwardSpeedMps: forward, yawRateDegS: turn, headingErrorDeg,
      drive: { gate: 'tracking', arcActive: arc, freeRangeM: freeRange, progressMps: progress,
        speedErrorMps: error, startFloorPercent: startFloor, throttleLimitPercent: ceiling, requestedThrottlePercent: throttle,
        requestedSteeringDegrees: steering } };
  }
}
