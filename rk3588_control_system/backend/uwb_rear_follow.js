import { pilotForSpeed } from './uwb_surge_model.js';
// Positive radial velocity means the gap is opening. The observation is
// always relative to the follower. No assumed ground speed or wave phase.
const wrap = angle => ((angle + 180) % 360 + 360) % 360 - 180;
const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));
const weight = (dt, tau) => 1 - Math.exp(-dt / tau);
const fastRotation = rate => clamp((Math.abs(rate) - 6) / 8, 0, 1);

export class RearFollowObserver {
  constructor() {
    this.at = null;
  }

  update(c, { at, distance, bearing, yaw, yawRate, now }) {
    const dt = this.at === null ? Infinity : (at - this.at) / 1000;
    const age = clamp((now - at) / 1000, 0, c.uwbTimeoutMs / 1000);
    // Smooth in the inertial frame. A repeated UWB packet can be projected
    // into the latest bow frame, but never contributes another derivative.
    const sight = wrap(bearing + yaw - yawRate * age);
    const reset = dt > c.uwbTimeoutMs / 1000;
    if (reset) {
      this.range = distance;
      this.sight = sight;
      this.rate = this.fastRate = this.sightRate = this.sightTrend = this.trend = 0;
      this.lastCoastAt = null;
    } else if (dt > 0) {
      const alpha = weight(dt, 0.14);
      const step = alpha * (distance - this.range);
      this.range += step;
      this.fastRate = clamp(step / dt, -3, 3);
      this.rate += alpha * (this.fastRate - this.rate);
      this.trend += weight(dt, 0.9) * (this.rate - this.trend);
      const turn = alpha * wrap(sight - this.sight);
      this.sight = wrap(this.sight + turn);
      this.sightRate += weight(dt, 0.28) * (clamp(turn / dt, -45, 45) - this.sightRate);
      this.sightTrend += weight(dt, 0.5) * (this.sightRate - this.sightTrend);
    }
    if (dt > 0) this.at = at;
    return { range: this.range, rate: this.rate, fastRate: this.fastRate, trend: this.trend, bearing: wrap(this.sight - yaw),
      sightRate: this.sightRate, sightTrend: this.sightTrend, dt: reset ? 0 : Math.max(0, dt), reset };
  }

  // A wave can open the gap briefly immediately after an emergency coast.
  // Resume thrust gradually until the measured opening persists.
  limitRestart(demand, distance, c) {
    if (demand.coast) this.lastCoastAt = this.at;
    if (this.lastCoastAt === null) return;
    const elapsed = (this.at - this.lastCoastAt) / 1000;
    if (elapsed >= 2.5) {
      this.lastCoastAt = null;
      return;
    }
    const cap = c.throttleAccelPercentS * 0.5 * elapsed
      + 20 * Math.max(0, distance - c.followingDistanceM - 2);
    demand.requested = Math.min(demand.requested, cap);
    demand.cruise = Math.min(demand.cruise, cap);
  }
}

// Integrate slowly on new observations only. The applied-thrust term removes
// windup while retaining cruise through short wave-induced braking events.
export function rearDemand(c, sample, { distance, cruise, throttle, steering, yawRate, brakingLimit, dt, pwmSpeedMps = null }) {
  const limit = c.relativeThrottleLimitPercent;
  const error = sample.range - c.followingDistanceM;
  const deadband = Math.min(0.03, c.rangeDeadbandM);
  const correction = Math.sign(error) * Math.max(0, Math.abs(error) - deadband);
  const closing = Math.max(0, -sample.rate);
  const margin = Math.max(0.05, c.prediction.measurement_noise_m ?? 0.12);
  if (sample.reset) cruise = 0;
  cruise += sample.dt * (0.65 * clamp(correction, -0.4, 0.65)
    + 6 * clamp(sample.rate, -0.85, 0.85) + (throttle - cruise) / 3.6);
  cruise = clamp(cruise, 0, Math.min(limit, throttle + 15));
  const speedLimit = c.commissioningMode ? Math.min(c.maxSpeedMps, c.commissioningSpeedMps) : c.maxSpeedMps;
  const approach = clamp(0.5 * c.rangeGain * correction, -c.maxReverseSpeedMps, speedLimit);
  // A sustained opening on a straight leg can require more than the
  // ordinary wave/turn allowance. Confirm it on both time scales. Keep
  // learned cruise when the gap stops growing, but give it up on closure.
  const ordinary = Math.min(limit, 75, 43 + 5 * Math.max(0, error - 0.4));
  const straight = sample.reversal ? 0 : clamp((20 - Math.abs(sample.bearing)) / 12, 0, 1)
    * clamp((20 - Math.abs(yawRate)) / 12, 0, 1);
  const space = clamp((Math.min(distance, sample.range) - c.followingDistanceM - 1.5) / 2, 0, 1);
  const opening = clamp((sample.trend - 0.05) / 0.3, 0, 1) * clamp(sample.rate / 0.15, 0, 1);
  const reserveThrust = Math.max(ordinary + opening * (limit - ordinary), Math.min(limit, cruise + 8));
  const headroom = straight * space * clamp(1 - Math.max(closing, -sample.trend) / 0.45, 0, 1);
  // Add only when the measured gap stays open on a straight leg. Never
  // promote a repeated fix, close pass, turn or reversal to extra thrust.
  const paceWeight = Number.isFinite(pwmSpeedMps) && sample.dt>0 && !sample.reset
    ? straight * clamp((Math.min(distance,sample.range)-c.followingDistanceM-1.85)/1.2,0,1)
      * clamp((Math.min(sample.rate,sample.trend)+.06)/.15,0,1) : 0;
  const matchPace = paceWeight ? Math.min(limit, pilotForSpeed(pwmSpeedMps
    + clamp(.65*sample.rate+.35*sample.trend,-.25,.5) + clamp(.13*correction,0,.18))) : 0;
  const pursuitLimit = Math.max(ordinary + headroom * (reserveThrust - ordinary),
    ordinary + paceWeight * (matchPace - ordinary));
  let requested = clamp(cruise + 32 * approach + 10 * sample.rate, 0, pursuitLimit);

  requested += paceWeight * Math.max(0, Math.min(pursuitLimit, matchPace) - requested);
  // Use the unfiltered gap for the protective envelope. Modulate deceleration
  // with excess closing speed and coast immediately on a rapid approach.
  const excess = closing - brakingLimit;
  if (excess > 0.02) {
    const decel = Math.min(c.throttleDecelPercentS, 4 + 10 * excess);
    requested = Math.min(requested, Math.max(0, throttle - decel * dt));
  }
  // Project the persistent part over a longer horizon. A brief wave crest
  // should reduce thrust less than an equally fast, sustained closing motion.
  const sustained = Math.max(0, -sample.trend);
  // Avoid restoring full pursuit thrust on turn exit while range is still
  // shrinking. Fade out this cap when matching speed or falling behind.
  const approachLoad = clamp(Math.min(sustained, closing) / 0.12, 0, 1);
  const nearLimit = 32 + 14 * Math.max(0, error - 0.4);
  requested = Math.min(requested, pursuitLimit - approachLoad * Math.max(0, pursuitLimit - nearLimit));
  const projectedGap = distance - c.followingDistanceM - 1.85 * sustained;
  // At the station with matching speeds, a zero position error calls for
  // zero extra thrust. Only retain thrust already used to match the lead.
  const matched = Math.min(throttle, cruise)
    * clamp(1 - Math.max(closing, sustained) / 0.15, 0, 1)
    * clamp((distance - c.safetyDistanceM) / Math.max(0.01, c.followingDistanceM - c.safetyDistanceM), 0, 1);
  requested = Math.min(requested, Math.max(matched, 85 * projectedGap));
  // A short turn can end with the motors still at pursuit thrust. Keep a
  // coasting reserve at close range even after the bow straightens out.
  // Do not clip matched cruise. Fade out on a persistent opening.
  const reserve = clamp((1.52 - correction) / 0.8, 0, 1)
    * clamp(1 - Math.max(0, sample.trend) / 0.25, 0, 1);
  const captureLimit = pursuitLimit - reserve * Math.max(0, pursuitLimit - 23);
  requested = Math.min(requested, Math.max(matched, captureLimit));
  if (sample.reversal) {
    // Avoid accelerating through the lateral clearance on a tight exit.
    const { side, remaining } = sample.reversal;
    const offset = sample.range * Math.sin((side * sample.bearing - remaining) * Math.PI / 180);
    const roomAlong = sample.range - 2 * Math.abs(offset) - 0.14 - 1.35 * closing;
    const radial = clamp((Math.abs(offset) - 0.12) / 0.22, 0, 1) * clamp((25 - remaining) / 10, 0, 1);
    const nearCap = Math.max(0, roomAlong * 70);
    requested = Math.min(requested, pursuitLimit - radial * Math.max(0, pursuitLimit - nearCap));
  }
  const room = distance - c.safetyDistanceM - margin - 0.6 * closing;
  if (room < 0.52) requested = Math.min(requested, Math.max(matched, 75 * Math.max(0, room / 0.52)));
  const rapid = Math.max(0, -sample.fastRate);
  // Limit extrapolation from a single noisy range difference.
  const rapidGap = distance - c.followingDistanceM - 1.35 * Math.min(rapid, closing + 0.2);
  // When the lead slows after a turn, the long trend can still indicate an
  // opening gap. Require both short estimates to agree before coasting early.
  const approachGap = distance - c.followingDistanceM - 1.7 * Math.min(rapid, closing);
  const coast = (closing > 0.35 && rapid > 0.35 && approachGap < margin)
    || ((closing > 0.45 || sustained > 0.28) && projectedGap < margin + 0.63 * closing)
    || (rapid > 0.8 && closing > 0.48 && rapidGap < margin);
  const settled = distance < c.followingDistanceM + margin + c.rangeDeadbandM && cruise < 12 && throttle < 12;
  if (coast || settled) requested = 0;
  if (distance < c.followingDistanceM + margin + 0.3 && closing > 0.1) cruise = Math.min(cruise, throttle);

  const turn = limitRearTurn(sample, { limit, pursuitLimit, closing, steering, yawRate },
    c.relativeSteeringLimitDeg, c.steeringSlewDegS);
  // Estimate lead course from the change of the inertial sight line.
  // Ease only the differential already carrying the bow into the turn.
  if (Number.isFinite(pwmSpeedMps) && pwmSpeedMps > .38 && !sample.reversal && !coast
      && Math.abs(sample.bearing) < 23 && sample.bearing*yawRate > 0 && turn.steer*yawRate > 0) {
    const rad = Math.PI / 180;
    const side = Math.sign(yawRate);
    const sight = (.65*sample.sightRate + .35*sample.sightTrend) * rad;
    const cross = sample.range*sight - pwmSpeedMps*Math.sin(sample.bearing*rad);
    const along = pwmSpeedMps*Math.cos(sample.bearing*rad) + sample.rate;
    const course = sample.bearing + Math.atan2(cross, along)/rad;
    const unwind = .55 + Math.abs(steering)/c.steeringSlewDegS*.5;
    const aligned = clamp((unwind*Math.abs(yawRate) + 4 - side*course)/9,0,1);
    const weight = aligned * clamp((Math.abs(yawRate)-1.2)/3,0,1)
      * clamp((along-.25)/.32,0,1) * clamp((23-Math.abs(sample.bearing))/8,0,1);
    turn.steer *= 1 - 0.65 * weight;
  }
  // During unwind the inside motor must speed up both to go straight
  // and to increase common thrust. Reserve its slew budget for steering
  // first, otherwise the motor limiter can halve the rate of return.
  const unwind = clamp(Math.sign(steering) * (steering - turn.steer), 0, c.steeringSlewDegS * dt);
  const steeringStep = fastRotation(yawRate) * unwind / 0.45;
  if (steering * yawRate > 0 && steeringStep > 0) {
    requested = Math.min(requested, throttle + Math.max(0, c.throttleAccelPercentS * dt - steeringStep));
  }
  return { cruise, requested: Math.min(requested, turn.throttleCap), approach, steer: turn.steer, coast };
}

// All angles are degrees and rates are degrees per second. The turn controller
// can only lower the thrust requested by the range controller.
function limitRearTurn(sample, { limit, pursuitLimit, closing, steering, yawRate }, steeringLimit, slewRate) {
  // Leave room to turn instead of driving through the target's line of sight.
  // This is an upper bound only; it cannot override braking or a coast.
  const turnLoad = clamp((Math.abs(sample.bearing) - 8) / 20, 0, 1);
  let throttleCap = limit - Math.max(0, limit - 23) * turnLoad;

  // Predict how much relative bearing will be consumed while returning the
  // differential to neutral. Subtract the moving line of sight, so a target
  // sweeping away at our yaw rate does not trigger premature counter-steer.
  const activeSteering = steering - clamp(steering, -3.4, 3.4);
  const unwindS = Math.min(1.2, Math.abs(activeSteering) / slewRate);
  const side = Math.sign(steering);
  const closingDegS = Math.max(0, side * (yawRate - sample.sightRate));
  const confidence = clamp((closingDegS - 6) / 8, 0, 1);
  const coastDeg = side * Math.min(42, closingDegS * (0.5 + 0.75 * unwindS)) * confidence;
  const leadS = 0.4 + 0.2 * turnLoad;
  const rotation = fastRotation(yawRate);
  const aim = (0.65 - 0.1 * rotation) * (sample.bearing - coastDeg + leadS * sample.sightRate)
    - (0.36 + 0.06 * rotation) * yawRate - 0.25 * activeSteering;
  // Keep counter-steer available. Limit turn build-up on close passes.
  const near = clamp((2.57 - sample.range) / 1.25, 0, 1);
  const turnLimit = 8.5 + turnLoad;
  const bound = Math.min(turnLimit, steeringLimit);
  // Fade pilot deadband compensation near alignment. Preserve counter-steer
  // through a fast crossing, even when the instantaneous bearing is zero.
  const activity = Math.max(Math.abs(sample.bearing), Math.abs(yawRate) / 2, Math.abs(sample.sightRate) / 2);
  const boost = 3.25 * clamp((activity - 1.5) / 3, 0, 1);
  const steer = clamp(aim + boost * clamp(aim / 0.9, -1, 1), -bound, bound);
  // Limit only steering still driving the bow toward the target. As the
  // angle runs out, avoid reapplying differential while the hull coasts.
  // Keep the full counter-steer request and allow for a moving sight line.
  const direction = Math.sign(sample.bearing);
  const toward = Math.max(0, direction * yawRate);
  const sight = direction * sample.sightRate;
  // Project a slowing sight line over the differential unwind interval.
  const slowing = clamp(direction * ((sample.sightTrend ?? sample.sightRate) - sample.sightRate), 0, 12);
  const futureSight = clamp(sight - 2.5 * slowing, -20, 15);
  // Leave more authority when the target is still sweeping away.
  const tracking = clamp((Math.abs(sample.bearing) - 7) / 12, 0, 1) * clamp(sight / 9, 0, 1);
  const damping = clamp((toward - futureSight - 1) / 5, 0, 1) * (1 - tracking);
  const turnApproach = clamp((toward - 5) / 8, 0, 1) * clamp((closing - 0.08) / 0.32, 0, 1);
  throttleCap = Math.min(throttleCap, pursuitLimit - turnApproach * Math.max(0, pursuitLimit - 28));
  // Hold back surge while turning at short range. The cap relaxes as the
  // gap opens, and never raises requested thrust when braking or stopped.
  const closeTurn = near * turnLoad * clamp((0.45 - sample.rate) / 0.45, 0, 1);
  throttleCap = Math.min(throttleCap, pursuitLimit - closeTurn * Math.max(0, pursuitLimit - 16));
  // Convert the remaining yaw-rate budget into differential above the pilot
  // deadband. Taper reapplication of the same steering near a bow crossing.
  const available = 0.77 * Math.abs(sample.bearing) + 1.4 * futureSight
    - 0.81 * toward - 1.5;
  const cap = Math.max(0, 3.3 + available / 3.5);
  const taper = clamp((14 - Math.abs(sample.bearing)) / 6, 0, 1)
    * clamp((toward - 2) / 4, 0, 1) * clamp((3 - futureSight) / 5, 0, 1);
  const ceiling = cap - taper * Math.max(0, cap - Math.max(0, direction * steering));
  // A fast turn can carry the bow through zero before differential thrust
  // returns to neutral, especially as the sight line stops sweeping.
  // Budget for hull inertia even while sight and bow are still co-rotating.
  const turnRoom = Math.abs(sample.bearing) - toward * (0.65 + 0.7 * unwindS);
  const fastTurn = clamp((toward - 9) / 9, 0, 1);
  const yawCap = Math.max(0, 3.4 + 0.32 * turnRoom + 0.12 * clamp(futureSight, 0, 15));
  const maxTurn = Math.min(turnLimit - near * Math.max(0, turnLimit - 6.25),
    turnLimit - fastTurn * Math.max(0, turnLimit - yawCap));
  const target = Math.min(maxTurn, direction * steer);
  const limited = direction ? direction * (target - damping * Math.max(0, target - ceiling)) : steer;
  if (!sample.reversal) return { throttleCap, steer: limited };
  // Near a reversal the tag can still be off the bow even after the two
  // hulls are parallel. Do not keep chasing that angle past the exit course.
  const { side: sign, remaining } = sample.reversal;
  const error = sign * sample.bearing - remaining;
  const lateral = sample.range * Math.sin(error * Math.PI / 180);
  const trim = clamp((remaining - 1) / 6, 0, 1) * clamp((0.68 + lateral) / 0.3, 0, 1);
  throttleCap = Math.min(throttleCap, pursuitLimit - trim * Math.max(0, pursuitLimit - 19));
  const blend = clamp((48 - Math.abs(error)) / 5, 0, 1) * clamp((43 - remaining) / 10, 0, 1);
  const effort = 0.54 * (remaining - 0.08 - 0.82 * sign * yawRate);
  const brake = clamp(effort + 3.37 * clamp(effort / 0.07, -1, 1), -bound, bound);
  // During the arc keep earlier counter-steering. Once nearly parallel
  // use measured yaw to damp both directions, including the return swing.
  const settle = Math.max(clamp((error + 7) / 5, 0, 1), clamp((9 - remaining) / 5, 0, 1));
  const approach = brake - (1 - settle) * Math.max(0, brake - sign * limited);
  return { throttleCap, steer: limited + blend * (sign * approach - limited) };
}

// Keep an inertial reference through a large turn. A yaw change alone is
// ambiguous: require both a settled entry and a sight line near the reciprocal.
export class RearReversal {
  update(c, u, yaw, rate, bearing, distance) {
    const at = u?.measurementUpdatedAt;
    if (![at, yaw, rate, bearing, distance].every(Number.isFinite)) return null;
    const identity = JSON.stringify([u.streamId, u.activeReceiverIds,
      (u.sensors || []).map(s => [s.receiverId, s.tagId])]);
    if (this.identity !== identity || at - this.at > c.uwbTimeoutMs || at < this.at) {
      this.identity = identity;
      this.at = this.lastStraight = at;
      this.anchor = yaw;
      this.stable = this.side = 0;
      this.exitOffset = null;
    }
    const dt = (at - this.at) / 1000;
    this.at = at;
    const delta = wrap(yaw - this.anchor);
    if (!this.side && dt > 0) {
      if (Math.abs(bearing) <= 6 && Math.abs(rate) < 3 && Math.abs(delta) < 20) {
        // Let the attitude estimator settle before averaging straight travel.
        const elapsed = this.stable - 2;
        const alpha = elapsed < 0 ? weight(dt, 1) : dt / Math.min(6, elapsed + dt);
        this.anchor = wrap(this.anchor + alpha * delta);
        this.stable += dt;
        this.lastStraight = at;
      }
      if (at - this.lastStraight > 16000) {
        this.identity = null;
        return null;
      }
      if (this.stable >= 2 && Math.abs(delta) > 115 && Math.abs(delta) < 170
          && Math.sign(delta) * (delta + bearing) > 145) {
        this.side = Math.sign(delta);
        this.since = at;
      }
    }
    if (!this.side) return null;
    const remaining = this.side * wrap(this.anchor + 180 - yaw);
    if (dt > 0) {
      const error = this.side * bearing - remaining;
      if (remaining > 80 || remaining < -20 || Math.abs(error) > 50
          || (remaining > 8 && at - this.since > 18000)) {
        this.identity = null;
        return null;
      }
      // Once aligned, use lateral motion to distinguish a fresh manoeuvre
      // from the bearing rising as we close an existing parallel offset.
      if (Math.abs(remaining) < 1.8 && Math.abs(rate) < 2.5) {
        const offset = distance * Math.sin(error * Math.PI / 180);
        if (this.exitOffset === null) {
          this.exitOffset = this.filteredOffset = offset;
          this.alignedAt = at;
        }
        this.filteredOffset += weight(dt, 0.45) * (offset - this.filteredOffset);
        if (at - this.alignedAt < 1000) this.exitOffset = this.filteredOffset;
        if (Math.abs(this.filteredOffset - this.exitOffset) > 0.48 + 0.025 * distance) {
          this.identity = null;
          return null;
        }
      }
    }
    return { side: this.side, remaining };
  }
}
