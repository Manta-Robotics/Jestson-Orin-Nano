// The map is relative to the vessel. UWB alone cannot establish an absolute
// swimming path, so trail samples must be labelled as relative-position history.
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
  const sampleAt = execution?.measurementAt;
  const offset = execution?.actualOffsetNE;
  if (execution?.safe !== true || !fresh(sampleAt, now, uwbMaxAgeMs)
    || !finite(offset?.north) || !finite(offset?.east)) return unavailableCinemaScene(
      telemetry.positionSource === 'stereo' ? 'stereo_unavailable' : 'uwb_unavailable',
      telemetry.positionSource === 'stereo' ? 'stereo_relative' : 'uwb_relative');

  const attitude = telemetry.attitude || {};
  const headingValid = fresh(attitude.updatedAt, now, headingMaxAgeMs) && finite(attitude.yaw);
  const feedback = gimbalFeedback || {};
  const gimbalValid = fresh(feedback.updatedAt, now, gimbalMaxAgeMs)
    && feedback.checksumValid === true && feedback.attitudeValid !== false
    && finite(feedback.yawDeg) && finite(feedback.pitchDeg);
  return {
    status: 'live', reason: null, source: telemetry.positionSource === 'stereo' ? 'stereo_relative' : 'uwb_relative', frame: 'boat_origin_ne', sample_at_ms: sampleAt,
    boat: { north_m: 0, east_m: 0, heading_deg: headingValid ? attitude.yaw : null },
    swimmer: { north_m: -offset.north, east_m: -offset.east }, trail: [],
    gimbal: { valid: gimbalValid, yaw_relative_deg: gimbalValid ? feedback.yawDeg : null,
      pitch_deg: gimbalValid ? feedback.pitchDeg : null, sample_at_ms: gimbalValid ? feedback.updatedAt : null }
  };
}
