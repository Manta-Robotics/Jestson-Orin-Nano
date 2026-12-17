const clamp = (value, low, high) => Math.max(low, Math.min(high, value));

// Angle in degrees, inner and outer motor commands in percent. Shared
// endpoints avoid a propulsion step when a noisy measurement crosses a band.
const TURN_POINTS = [[45, 12, 62], [90, 10, 70], [150, 0, 80], [180, 0, 90]];

export function bearingTurnTargets(bearingDeg, previousSide = 0) {
  const angle = clamp(Math.abs(bearingDeg), 45, 180);
  const side = angle >= 170 && previousSide ? previousSide : Math.sign(bearingDeg);
  const i = Math.max(1, TURN_POINTS.findIndex(point => angle <= point[0]));
  const [lo, inner, outer] = TURN_POINTS[i - 1];
  const [hi, nextInner, nextOuter] = TURN_POINTS[i];
  const t = (angle - lo) / (hi - lo);
  return { side, inner: inner + t * (nextInner - inner), outer: outer + t * (nextOuter - outer) };
}

// Ramp both motors together so starting a tight turn cannot introduce a
// forward surge. A positive steering angle gives the left motor more thrust.
export function bearingTurnDrive(c, target, { throttle, steering, dt, throttleCap, braking, clearance }) {
  // Shed common thrust first when close. Scaling both propellers equally
  // can leave a turn radius larger than the distance to a stationary tag.
  const common = target.inner * clamp((clearance - c.safetyResumeDistanceM)
    / Math.max(0.05, c.minimumThrottleRangeErrorM), 0, 1);
  const turn = (target.outer - target.inner) / 2;
  const mean = common + turn;
  const scale = Math.min(1, c.relativeThrottleLimitPercent / (mean + turn),
    c.relativeSteeringLimitDeg / 0.45 / turn, throttleCap / mean);
  const requested = mean * scale;
  const deltaMean = requested - throttle;
  const deltaTurn = target.side * turn * scale - steering / 0.45;
  let fraction = 1;
  for (const delta of [deltaMean + deltaTurn, deltaMean - deltaTurn]) {
    if (delta > 0) fraction = Math.min(fraction, c.throttleAccelPercentS * dt / delta);
    if (delta < 0) fraction = Math.min(fraction, -c.throttleDecelPercentS * dt / delta);
  }
  if (deltaTurn) fraction = Math.min(fraction, c.steeringSlewDegS * dt / (0.45 * Math.abs(deltaTurn)));
  const nextMean = clamp(throttle + fraction * deltaMean, 0, braking ? requested : c.relativeThrottleLimitPercent);
  const bound = Math.min(nextMean, c.relativeThrottleLimitPercent - nextMean, c.relativeSteeringLimitDeg / 0.45);
  const nextTurn = clamp(steering / 0.45 + fraction * deltaTurn, -bound, bound);
  let nextSteering = nextTurn === 0 ? 0 : nextTurn * 0.45;
  if (Math.abs(nextSteering) / 45 * 100 > nextMean) nextSteering *= 1 - Number.EPSILON;
  return { requested, throttle: nextMean, steering: nextSteering,
    inner: common * scale, outer: (mean + turn) * scale };
}

// Keep the existing forward follower, but do not multiply its two heading
// slowdowns all the way to zero while the rear-only arc is still inactive.
export function frontTurnReference(config, bearingDeg) {
  const magnitude = Math.abs(bearingDeg);
  if (!config.arcFollow?.enabled || !Number.isFinite(magnitude) || magnitude > 90) return { active: false };
  const alignment = clamp((config.bearingStopDeg - magnitude)
    / (config.bearingStopDeg - config.bearingSlowdownDeg), 0, 1);
  const headingScale = Math.max(config.traditionalMinimumTurnSpeedScale,
    Math.cos(magnitude * Math.PI / 180));
  const floor = clamp(config.traditionalMinimumTurnSpeedScale, 0.1, 0.3);
  return { active: alignment * headingScale < floor, speedScale: floor };
}

export function turnModelThrottle(config, speedMps) {
  const model = config.relativeNmpc || {};
  const cruise = model.model_cruise_speed_mps ?? 0.8;
  const exponent = model.surge_map_exponent ?? 0.5;
  return clamp(config.relativeThrottleLimitPercent * Math.pow(Math.max(0, speedMps) / cruise, 1 / exponent),
    0, config.relativeThrottleLimitPercent);
}

// A low uncalibrated speed-model output is not proof that the ESC can start.
// Use the configured effective-thrust floor only on live, GPS-free turns, and
// fade it out with stopping clearance. It never overrides a stop or braking.
export function minimumTurnThrottle(config, { distanceM, desiredSpeedMps, braking = false,
  stopped = false, gpsActive = false, observed = true }) {
  if (stopped || braking || gpsActive || !observed || !(desiredSpeedMps > 0)) return 0;
  const standOff = Math.max(config.followingDistanceM, config.safetyDistanceM);
  const noise = Math.max(0.02, config.prediction?.measurement_noise_m ?? 0.12);
  const clearance = Math.max(0, distanceM - standOff - noise);
  const distanceScale = clamp(clearance / Math.max(0.05, config.minimumThrottleRangeErrorM ?? 0.35), 0, 1);
  const speedScale = clamp(desiredSpeedMps / config.arcFollow.max_speed_mps, 0, 1);
  return clamp(config.minimumEffectiveThrottlePercent ?? 0, 0, config.relativeThrottleLimitPercent)
    * distanceScale * speedScale;
}
