// L2 produces body-FRD metres. This is the sole compatibility boundary to the
// existing L3 follow/cinema controllers; the original UWB receiver is untouched.
import { uwbObservationQuarantined } from './uwb_quality.js';

const RAD = Math.PI / 180;
const fresh = (at, now, age) => Number.isFinite(at) && at > 0 && at <= now && now - at <= age;
const normalize = degrees => ((degrees + 180) % 360 + 360) % 360 - 180;

export function uwbRelativeObservation(uwb = {}, { now = Date.now(), maxAgeMs = 1000, calibration = {}, target = 'swimmer' } = {}) {
  const at = Object.hasOwn(uwb, 'measurementUpdatedAt') ? uwb.measurementUpdatedAt : uwb.updatedAt;
  const c = uwb.coordinateCalibration || calibration;
  const azimuth = uwb.azimuthDeg;
  const bearing = Number.isFinite(uwb.followBearingDeg) ? normalize(uwb.followBearingDeg)
    : normalize(azimuth * (c.bearingSign ?? 1) * (c.bearingScale ?? 1) + (c.bearingOffsetDeg ?? 0));
  const selected = (uwb.sensors || []).filter(sensor =>
    !uwb.activeReceiverIds?.length || uwb.activeReceiverIds.includes(sensor.receiverId));
  const tagIds = new Set(selected.map(sensor => sensor.tagId).filter(id => id != null));
  const valid = uwb.online === true && uwb.fresh === true && fresh(at, now, maxAgeMs)
    && Number.isFinite(uwb.distanceM) && uwb.distanceM > 0
    && Number.isFinite(azimuth) && Math.abs(azimuth) <= 180 && Number.isFinite(bearing)
    && (!uwb.measurementStatus || ['trusted', 'legacy'].includes(uwb.measurementStatus))
    && !['suspect', 'quarantined', 'recovering'].includes(uwb.occlusionDiagnostics?.state)
    && tagIds.size <= 1
    && !selected.some(sensor => sensor.valid === false || uwbObservationQuarantined(sensor));
  return { schema_version: 1, sensor_id: 'uwb-selected', source: 'uwb',
    target_type: target, model_id: null, captured_at_ms: at ?? null,
    frame_id: `uwb:${at ?? 'none'}`, status: valid ? 'detected' : 'no_target', image: null,
    model_confidence: null, position: valid ? { frame: 'body_frd', valid: true,
      forward_m: uwb.distanceM * Math.cos(bearing * RAD), right_m: uwb.distanceM * Math.sin(bearing * RAD),
      down_m: 0, calibration_id: 'uwb-config' } : null };
}

export function validRelativeObservation(observation, now, maxAgeMs) {
  const p = observation?.position;
  return observation?.status === 'detected' && fresh(observation.captured_at_ms, now, maxAgeMs)
    && p?.frame === 'body_frd' && p.valid === true
    && [p.forward_m, p.right_m, p.down_m].every(Number.isFinite)
    && Math.hypot(p.forward_m, p.right_m) > 0;
}

// A receiver can still report a fresh short range without a usable azimuth.
// Keep this veto during visual takeover, without carrying radio pose or quality
// flags into the stereo observation. Never renew an old range's timestamp.
function fallbackSafetyRange(observation, radio, now, maxAgeMs) {
  const p = observation.position;
  let closest = { distance_m: Math.hypot(p.forward_m, p.right_m), captured_at_ms: observation.captured_at_ms };
  function include(distance, at) {
    if (fresh(at, now, maxAgeMs) && Number.isFinite(distance) && distance >= 0 && distance < closest.distance_m)
      closest = { distance_m: distance, captured_at_ms: at };
  }
  include(radio?.rawDistanceM, radio?.rawDistanceUpdatedAt);
  for (const sensor of radio?.sensors || []) {
    include(sensor.rawDistanceM, sensor.rawDistanceUpdatedAt);
    const raw = sensor.rawObservation;
    if (raw && raw.tagId === sensor.tagId) include(raw.distanceM, raw.at);
  }
  return closest;
}

export function selectRelativeControlTelemetry({ telemetry = {}, source = 'uwb', target = 'swimmer',
  perception, fusion = null, now = Date.now(), maxAgeMs = 1000, calibration = {} } = {}) {
  const stereo = source === 'stereo';
  const observation = stereo ? perception?.latest('stereo', target, now)
    : source === 'uwb+vision' ? fusion?.observation ?? null
      : uwbRelativeObservation(telemetry.uwb, { now, maxAgeMs, calibration, target });
  // Pure UWB retains its established quality/prediction/last-point semantics.
  // Publish the common head without replacing receiver timestamps or raw fields.
  if (source === 'uwb') return { ...telemetry, relativeObservation: observation, positionSource: source };
  const valid = validRelativeObservation(observation, now, maxAgeMs);
  const p = observation?.position;
  // Both follow controllers enter here after the same admission and freshness checks.
  const boat = !stereo && valid && fusion?.targetBoat?.state==='measured' ? fusion.targetBoat : null;
  // A stereo loss must never inherit the distance, receiver identity, raw safety
  // samples, extrapolation or freshness of an unrelated live UWB beacon.
  const stereoFallback = source === 'uwb+vision' && valid && observation.source === 'stereo';
  const visual = stereo || stereoFallback;
  const legacy = visual ? {} : telemetry.uwb || {};
  const bearing = valid ? Math.atan2(p.right_m, p.forward_m) / RAD : null;
  const fusionSafety = stereoFallback ? fallbackSafetyRange(observation, telemetry.uwb, now, maxAgeMs)
    : valid && (observation.source === 'uwb+vision' ||
        (source === 'uwb+vision' && target === 'vessel' && observation.source === 'uwb' && observation.measured_position))
      ? observation.safety_range : null;
  return { ...telemetry, relativeObservation: observation ?? null, positionSource: source,
    ...(boat ? {targetBoat:{id:boat.id,position:boat.position,measuredAt:boat.measuredAt,
        relativeVelocityMps:boat.relativeVelocityMps,courseDeg:boat.courseDeg}} : {}),
    guidanceSource: valid ? observation.source : 'unavailable',
    fusionReason: stereo ? (valid ? 'stereo_ready' : 'stereo_unavailable') : fusion?.reason,
    uwb: { ...legacy, online: valid, fresh: valid,
      distanceM: valid ? Math.hypot(p.forward_m, p.right_m) : null,
      azimuthDeg: visual ? bearing : legacy.azimuthDeg, followBearingDeg: bearing, coordinateFrame: 'body_frd',
      measurementUpdatedAt: observation?.captured_at_ms ?? null,
      updatedAt: observation?.captured_at_ms ?? null,
      measurementStatus: valid ? 'trusted' : 'unavailable',
      controlSource: source, sensors: legacy.sensors || [],
      ...(fusionSafety ? { fusedSafetyDistanceM: fusionSafety.distance_m,
        fusedSafetyUpdatedAt: fusionSafety.captured_at_ms } : {}),
      ...(stereoFallback ? { stereoFallback: true,
        rejectionReason: telemetry.uwb?.rejectionReason === 'target_identity_changed' ? 'target_identity_changed' : null } : {}),
      ...(visual ? { directControl: true, rawDistanceM: valid ? Math.hypot(p.forward_m, p.right_m) : null,
        rawDistanceUpdatedAt: observation?.captured_at_ms ?? null } : {}) } };
}

export function stereoDiagnostics(observation, now = Date.now(), maxAgeMs = 500) {
  const valid = validRelativeObservation(observation, now, maxAgeMs), p = observation?.position;
  return { enabled: true, status: valid ? 'stereo' : 'unavailable', reason: valid ? 'stereo_ready' : 'stereo_unavailable',
    uwb: { valid: false }, vision: { valid, modelId: observation?.model_id ?? null,
      confidence: observation?.model_confidence ?? null, ageMs: observation ? now - observation.captured_at_ms : null,
      distanceM: valid ? Math.hypot(p.forward_m, p.right_m) : null }, observation: observation ?? null,
    result: { valid, source: 'stereo', distanceM: valid ? Math.hypot(p.forward_m, p.right_m) : null,
      bearingDeg: valid ? -Math.atan2(p.right_m, p.forward_m) / RAD : null,
      xM: valid ? p.forward_m : null, yM: valid ? -p.right_m : null,
      measurementUpdatedAt: observation?.captured_at_ms ?? null } };
}
