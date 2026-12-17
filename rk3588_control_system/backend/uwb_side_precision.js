import { normalizeAngleDeg } from './uwb_follow.js';

const RAD = Math.PI / 180;
const clamp = (value, low, high) => Math.min(high, Math.max(low, value));
const fraction = (seconds, timeConstant) => 1 - Math.exp(-seconds / timeConstant);

function estimateVelocity(samples, start, end) {
  const rows = samples.filter(point => point.t >= start && point.t <= end);
  if (rows.length < 6 || rows.at(-1).t - rows[0].t < 0.75) return null;
  const mean = rows.reduce((sum, point) => ({
    t: sum.t + point.t / rows.length,
    x: sum.x + point.x / rows.length,
    y: sum.y + point.y / rows.length,
  }), { t: 0, x: 0, y: 0 });
  let variance = 0, covarianceX = 0, covarianceY = 0;
  for (const point of rows) {
    const dt = point.t - mean.t;
    variance += dt * dt;
    covarianceX += dt * (point.x - mean.x);
    covarianceY += dt * (point.y - mean.y);
  }
  return { x: covarianceX / variance, y: covarianceY / variance, midpoint: mean.t };
}

export function encodeSidePilotDeadband(throttle, steering, calibration) {
  const normalizedThrottle = clamp(throttle / 100, 0, 1);
  if (normalizedThrottle === 0) return { throttle: 0, steering: 0 };
  // Reserve one input increment for independent Pixhawk rounding of the axes.
  const steeringLimit = Math.max(0, normalizedThrottle * 0.8 - 0.0025);
  const normalizedSteering = clamp(steering / 45, -steeringLimit, steeringLimit);
  function encode(value, deadband) {
    return value === 0 ? 0 : Math.sign(value) * (deadband + Math.abs(value) * (1 - deadband));
  }
  return {
    throttle: 100 * encode(normalizedThrottle, calibration.throttle_deadband),
    steering: 45 * encode(normalizedSteering, calibration.steering_deadband),
  };
}

export class UwbSidePrecision {
  constructor(settings) {
    this.settings = settings;
    this.reset();
  }

  reset() {
    this.bodyYaw = null;
    this.motorThrust = 0;
    this.modelSpeed = 0;
    this.velocityBias = { x: 0, y: 0 };
    this.own = { x: 0, y: 0 };
    this.poses = [];
    this.samples = [];
    this.lastFrame = -Infinity;
    this.targetVelocity = null;
    this.turnRate = 0;
    this.trim = 0;
    this.pace = null;
    this.locked = false;
  }

  observe({ now, dt, yawDeg, yawRateDegS, frames, navigation, motorDemand }) {
    if (dt <= 0) return null;
    const predictedYaw = normalizeAngleDeg((this.bodyYaw ?? yawDeg) + yawRateDegS * dt);
    this.bodyYaw = normalizeAngleDeg(predictedYaw + fraction(dt, 0.65) * normalizeAngleDeg(yawDeg - predictedYaw));
    const yaw = this.bodyYaw * RAD;
    const left = motorDemand.left >= 0.04 ? motorDemand.left : 0;
    const right = motorDemand.right >= 0.04 ? motorDemand.right : 0;
    this.motorThrust += fraction(dt, 0.15) * ((left + right) * 0.5 - this.motorThrust);
    const steadySpeed = this.motorThrust * this.settings.surge_mps_per_percent * 100;
    this.modelSpeed += fraction(dt, 0.83) * (steadySpeed - this.modelSpeed);
    const modelX = this.modelSpeed * Math.cos(yaw);
    const modelY = this.modelSpeed * Math.sin(yaw);
    const biasMix = fraction(dt, 1.6);
    this.velocityBias.x += biasMix * (clamp(navigation.x - modelX, -0.3, 0.3) - this.velocityBias.x);
    this.velocityBias.y += biasMix * (clamp(navigation.y - modelY, -0.3, 0.3) - this.velocityBias.y);
    const ownVelocity = {
      x: 0.28 * navigation.x + 0.72 * (modelX + this.velocityBias.x),
      y: 0.28 * navigation.y + 0.72 * (modelY + this.velocityBias.y),
    };
    const time = now / 1000;
    this.own.x += ownVelocity.x * dt;
    this.own.y += ownVelocity.y * dt;
    this.poses.push({ ...this.own, yaw: this.bodyYaw, t: time });
    this.poses = this.poses.filter(pose => pose.t >= time - 5);
    for (const frame of frames) {
      if (frame.at <= this.lastFrame || frame.at > now) continue;
      this.lastFrame = frame.at;
      const t = (frame.at - this.settings.sensor_delay_ms) / 1000;
      const nextIndex = this.poses.findIndex(pose => pose.t >= t);
      if (nextIndex <= 0) continue;
      const before = this.poses[nextIndex - 1], after = this.poses[nextIndex];
      const mix = (t - before.t) / (after.t - before.t);
      const direction = (before.yaw + mix * normalizeAngleDeg(after.yaw - before.yaw) + frame.bearingDeg) * RAD;
      this.samples.push({
        t,
        x: before.x + mix * (after.x - before.x) + frame.distanceM * Math.cos(direction),
        y: before.y + mix * (after.y - before.y) + frame.distanceM * Math.sin(direction),
      });
    }
    this.samples = this.samples.filter(sample => sample.t >= time - 5);
    const latest = this.samples.at(-1);
    if (!latest || time - latest.t >= 0.27) return null;
    const velocity = estimateVelocity(this.samples, latest.t - 2.7, latest.t);
    if (!velocity) return null;
    const previous = estimateVelocity(this.samples, latest.t - 3.42, latest.t - 0.72);
    const speed = Math.hypot(velocity.x, velocity.y);
    const course = Math.atan2(velocity.y, velocity.x) / RAD;
    const priorCourse = previous ? Math.atan2(previous.y, previous.x) / RAD : course;
    const priorSpeed = previous ? Math.hypot(previous.x, previous.y) : speed;
    const interval = previous ? Math.max(0.35, velocity.midpoint - previous.midpoint) : 1;
    const turn = Math.min(speed, priorSpeed) > 0.085
      ? clamp(normalizeAngleDeg(course - priorCourse) / interval, -7, 7) : 0;
    this.turnRate += fraction(dt, 0.72) * (turn - this.turnRate);
    const lead = clamp(time - velocity.midpoint, 0, 1.6);
    const nextCourse = (course + 0.9 * this.turnRate * lead) * RAD;
    const nextSpeed = clamp(speed + clamp((speed - priorSpeed) / interval, -0.08, 0.08) * lead, 0, 0.8);
    const nextVelocity = { x: nextSpeed * Math.cos(nextCourse), y: nextSpeed * Math.sin(nextCourse) };
    this.targetVelocity ??= nextVelocity;
    const velocityMix = fraction(dt, 0.42);
    this.targetVelocity.x += velocityMix * (nextVelocity.x - this.targetVelocity.x);
    this.targetVelocity.y += velocityMix * (nextVelocity.y - this.targetVelocity.y);
    const recent = this.samples.filter(sample => sample.t >= latest.t - 0.48);
    const position = recent.reduce((sum, sample) => ({
      x: sum.x + (sample.x + (time - sample.t) * this.targetVelocity.x) / recent.length,
      y: sum.y + (sample.y + (time - sample.t) * this.targetVelocity.y) / recent.length,
    }), { x: -this.own.x, y: -this.own.y });
    const ownSpeed = Math.max(0, ownVelocity.x * Math.cos(yaw) + ownVelocity.y * Math.sin(yaw));
    return { position, ownVelocity, ownSpeed };
  }

  command(input) {
    const observation = this.observe(input);
    if (!observation || !input.canDrive) return null;
    const { dt, yawRateDegS, referenceBearing, distanceM, distanceFloorM, toleranceDeg, courseDeg, throttleMax, steeringMax, speedMax } = input;
    const { position: { x, y }, ownVelocity, ownSpeed } = observation;
    const side = Math.sign(referenceBearing), range = Math.hypot(x, y);
    const bearing = normalizeAngleDeg(Math.atan2(y, x) / RAD - this.bodyYaw);
    const angleError = normalizeAngleDeg(bearing - referenceBearing);
    if (range <= distanceFloorM || Math.sign(bearing) !== side
        || range > distanceM + (this.locked ? 1.05 : 0.68)
        || Math.abs(angleError) > (this.locked ? 49 : 36)) {
      this.locked = false;
      this.pace = null;
      this.trim = 0;
      return null;
    }
    this.locked = true;
    const velocity = this.targetVelocity;
    const leadSpeed = Math.hypot(velocity.x, velocity.y);
    const leadCourse = leadSpeed > 0.10 ? Math.atan2(velocity.y, velocity.x) / RAD : courseDeg;
    const course = leadCourse * RAD, targetAngle = referenceBearing * RAD;
    const along = x * Math.cos(course) + y * Math.sin(course);
    const across = -x * Math.sin(course) + y * Math.cos(course);
    const curvatureRate = 0.94 * this.turnRate;
    const turn = curvatureRate * RAD;
    const margin = Math.max(Math.min(0.13, Math.max(0, -turn * side) * 2.2),
      0.09 * clamp((0.30 - leadSpeed) / 0.11, 0, 1));
    const lateral = 0.37 * (across - (distanceM + margin) * Math.sin(targetAngle));
    const advance = leadSpeed + turn * across + 0.39 * (along - distanceM * Math.cos(targetAngle));
    const yawError = normalizeAngleDeg(leadCourse - this.bodyYaw);
    const trimAngle = clamp(Math.atan2(lateral, Math.max(0.15, advance)) / RAD, -20, 20);
    const bias = -side * clamp(25 * (range - distanceM - margin), -5.5, 5.5);
    const budget = Math.max(1, toleranceDeg - 3.5);
    const heading = clamp(normalizeAngleDeg(yawError + trimAngle),
      angleError - Math.min(budget, bias + 4), angleError - Math.max(-budget, bias - 4));
    const bearingRate = (x * (velocity.y - ownVelocity.y) - y * (velocity.x - ownVelocity.x))
      / Math.max(0.3, range * range) / RAD;
    const angleWeight = 0.53 * clamp((Math.abs(angleError) - 3) / 5, 0, 1);
    const desiredYawRate = clamp(1.17 * heading
      + curvatureRate * (1 - angleWeight) + clamp(bearingRate, -10, 10) * angleWeight, -13, 13);
    const steeringLimit = Math.min(3.5, steeringMax);
    const steering = clamp(0.22 * desiredYawRate + 0.11 * (desiredYawRate - yawRateDegS), -steeringLimit, steeringLimit);
    const localHeading = (heading - yawError) * RAD;
    const targetSpeed = clamp(advance * Math.cos(localHeading) + lateral * Math.sin(localHeading), 0, Math.min(speedMax, 0.52));
    this.pace ??= targetSpeed;
    const slowWeight = clamp((0.27 - leadSpeed) / 0.09, 0, 1);
    const acceleration = 0.19 * slowWeight + 0.55 * (1 - slowWeight);
    this.pace += clamp(targetSpeed - this.pace, -0.32 * dt, acceleration * dt);
    const speedError = this.pace - ownSpeed;
    if (ownSpeed > 0.04 || this.pace > 0.08) this.trim = clamp(this.trim + 2.3 * speedError * dt, -4, 5);
    let throttle = this.pace / this.settings.surge_mps_per_percent + 8 * speedError + this.trim;
    if (Math.abs(steering) > 0.25 && (this.pace >= 0.035 || Math.abs(angleError) > 3.5)) {
      const minimum = Math.max(0, 4 - Math.abs(steering) * 100 / 45);
      throttle = Math.max(throttle, Math.min(5.8, minimum + 1), Math.min(7, Math.abs(steering) / 0.36));
    }
    throttle = clamp(throttle, 0, throttleMax);
    return {
      throttlePercent: throttle,
      steeringDegrees: clamp(steering, -throttle * 0.36, throttle * 0.36),
      sidePrecision: { speed: ownSpeed, targetSpeed: leadSpeed, targetCourse: leadCourse, curveRate: curvatureRate, currentBearing: bearing, heading, speedGoal: this.pace, requested: desiredYawRate },
    };
  }
}
