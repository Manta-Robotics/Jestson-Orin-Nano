import { validRelativeObservation } from './relative_position_control.js';

const RAD = Math.PI / 180;
const finite = Number.isFinite;
const fresh = (at, now, maxAgeMs) => finite(at) && at > 0 && at <= now && now - at <= maxAgeMs;

export function unavailableCinemaScene(reason = 'awaiting_uwb', source = 'uwb_relative') {
  return {
    status: 'unavailable', reason, source, frame: 'boat_origin_ne', sample_at_ms: null,
    boat: { north_m: null, east_m: null, heading_deg: null },
    swimmer: { north_m: null, east_m: null }, trail: [],
    gimbal: { valid: false, yaw_relative_deg: null, pitch_deg: null, sample_at_ms: null }
  };
}

export function buildCinematographyScene({ execution, telemetry = {}, gimbalFeedback,
  now = Date.now(), uwbMaxAgeMs = 1000, headingMaxAgeMs = 1000, gimbalMaxAgeMs = 300 } = {}) {
  const stereo = telemetry.positionSource === 'stereo';
  const source = stereo ? 'stereo_relative' : 'uwb_relative';
  const attitude = telemetry.attitude || {};
  const headingValid = fresh(attitude.updatedAt, now, headingMaxAgeMs) && finite(attitude.yaw);
  const observation = telemetry.relativeObservation;
  let sampleAt, swimmer;
  let relativeBearing = null;
  let frame = 'boat_origin_ne';
  if (Object.hasOwn(telemetry, 'relativeObservation')) {
    if (observation?.source !== (stereo ? 'stereo' : 'uwb')
      || !validRelativeObservation(observation, now, uwbMaxAgeMs)) {
      return unavailableCinemaScene(stereo ? 'stereo_unavailable' : 'uwb_unavailable', source);
    }
    sampleAt = observation.captured_at_ms;
    const { forward_m, right_m } = observation.position;
    relativeBearing = Math.atan2(right_m, forward_m) / RAD;
    if (headingValid) {
      const yawAtSample = attitude.yaw + (finite(attitude.yawRateDegS) ? attitude.yawRateDegS : 0)
        * (sampleAt - attitude.updatedAt) / 1000;
      const cos = Math.cos(yawAtSample * RAD);
      const sin = Math.sin(yawAtSample * RAD);
      swimmer = { north_m: forward_m * cos - right_m * sin, east_m: forward_m * sin + right_m * cos };
    } else {
      frame = 'boat_origin_frd';
      swimmer = { forward_m, right_m };
    }
  } else {
    sampleAt = execution?.measurementAt;
    const offset = execution?.actualOffsetNE;
    if (execution?.safe !== true || !fresh(sampleAt, now, uwbMaxAgeMs)
      || !finite(offset?.north) || !finite(offset?.east)) {
      return unavailableCinemaScene(stereo ? 'stereo_unavailable' : 'uwb_unavailable', source);
    }
    swimmer = { north_m: -offset.north, east_m: -offset.east };
  }
  const feedback = gimbalFeedback || {};
  const gimbalValid = fresh(feedback.updatedAt, now, gimbalMaxAgeMs)
    && feedback.checksumValid === true && feedback.attitudeValid !== false
    && finite(feedback.yawDeg) && finite(feedback.pitchDeg);
  return {
    status: 'live', reason: null, source, frame, sample_at_ms: sampleAt,
    boat: { north_m: 0, east_m: 0, heading_deg: headingValid ? attitude.yaw : null },
    swimmer, relative_bearing_deg: relativeBearing, trail: [],
    gimbal: { valid: gimbalValid, yaw_relative_deg: gimbalValid ? feedback.yawDeg : null,
      pitch_deg: gimbalValid ? feedback.pitchDeg : null, sample_at_ms: gimbalValid ? feedback.updatedAt : null }
  };
}
