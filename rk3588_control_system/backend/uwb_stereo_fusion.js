import { FUSION_DEFAULTS } from '../frontend/js/uwb-vision-core.js';
import { validRelativeObservation } from './relative_position_control.js';

const RAD = Math.PI / 180;
const wrap = a => ((a + 180) % 360 + 360) % 360 - 180;
const bearing = p => -Math.atan2(p.right_m, p.forward_m) / RAD; // UI uses left-positive.
const range = p => Math.hypot(p.forward_m, p.right_m);
const age = (o, now) => Number.isFinite(o?.captured_at_ms) ? now - o.captured_at_ms : null;

// Select the live observation on every tick. The requested mode remains fusion
// through either outage, so a recovered sensor can contribute immediately.
export function evaluateUwbStereo({ uwb, stereo, now = Date.now(), enabled = false, config = {},
    target = uwb?.target_type ?? stereo?.target_type, maxAgeMs = Infinity } = {}) {
  const c = { ...FUSION_DEFAULTS, maxDistanceDifferenceM: 2, ...config };
  const uv = validRelativeObservation(uwb, now, Math.min(maxAgeMs, c.uwbTimeoutMs));
  const sv = stereo?.source === 'stereo' && stereo.target_type === target
    && stereo.selection_reason !== 'ambiguous'
    && validRelativeObservation(stereo, now, Math.min(maxAgeMs, 500, c.visionTimeoutMs));
  const conf = stereo?.model_confidence;
  const confident = sv && Number.isFinite(conf) && conf >= c.minConfidence && conf <= 1;
  const box = stereo?.image?.bbox_xyxy_px;
  const state = { enabled, evaluatedAt: now, status: 'disabled', reason: 'disabled',
    uwb: { valid: uv, ageMs: age(uwb, now), distanceM: uv ? range(uwb.position) : null,
      bearingDeg: uv ? bearing(uwb.position) : null },
    vision: { valid: confident, modelId: stereo?.model_id ?? null, ageMs: age(stereo, now), distanceM: sv ? range(stereo.position) : null,
      bearingDeg: sv ? bearing(stereo.position) : null, confidence: Number.isFinite(conf) ? conf : null,
      box: box ? { x: (box[0] + box[2]) / 2, y: (box[1] + box[3]) / 2, w: box[2] - box[0], h: box[3] - box[1],
        frame_w: stereo.image.width, frame_h: stereo.image.height } : null },
    skewMs: null, bearingDifferenceDeg: null, distanceDifferenceM: null, visionContribution: 0,
    result: null, observation: null };
  if (!enabled) return state;
  if (!uv && !confident) return { ...state, status: 'waiting', reason: 'position_unavailable' };
  let observation = uwb;
  state.status = 'uwb_only'; state.reason = sv ? 'low_confidence' : 'stereo_unavailable';
  if (!uv) {
    observation = stereo;
    state.status = 'stereo_only'; state.reason = 'uwb_unavailable'; state.visionContribution = 1;
  } else if (confident) {
    state.skewMs = Math.abs(uwb.captured_at_ms - stereo.captured_at_ms);
    state.bearingDifferenceDeg = wrap(bearing(stereo.position) - bearing(uwb.position));
    state.distanceDifferenceM = Math.abs(range(stereo.position) - range(uwb.position));
    if (state.skewMs > c.maxSkewMs) state.reason = 'unsynchronized';
    else if (Math.abs(state.bearingDifferenceDeg) > c.maxBearingDifferenceDeg) {
      state.status = 'conflict'; state.reason = 'bearing_conflict';
    } else if (state.distanceDifferenceM > c.maxDistanceDifferenceM) {
      state.status = 'conflict'; state.reason = 'distance_conflict';
    } else {
      const weight = c.visionWeight * conf;
      const mix = key => uwb.position[key] * (1 - weight) + stereo.position[key] * weight;
      observation = { ...uwb, source: 'uwb+vision', sensor_id: 'uwb-stereo-fusion', model_id: stereo.model_id,
        frame_id: stereo.frame_id, image_captured_at_ms: stereo.captured_at_ms,
        captured_at_ms: Math.min(uwb.captured_at_ms, stereo.captured_at_ms),
        image: stereo.image, model_confidence: conf,
        position: { frame: 'body_frd', valid: true, forward_m: mix('forward_m'), right_m: mix('right_m'),
          down_m: mix('down_m'), calibration_id: stereo.position.calibration_id },
        safety_range: { distance_m: Math.min(range(uwb.position), range(stereo.position)),
          captured_at_ms: Math.min(uwb.captured_at_ms, stereo.captured_at_ms) },
        contributors: { uwb_frame_id: uwb.frame_id, uwb_captured_at_ms: uwb.captured_at_ms,
          stereo_frame_id: stereo.frame_id, stereo_captured_at_ms: stereo.captured_at_ms } };
      state.status = 'fused'; state.reason = 'tracking'; state.visionContribution = weight;
    }
  }
  state.observation = observation;
  state.result = { valid: true, source: observation.source, distanceM: range(observation.position),
    bearingDeg: bearing(observation.position), xM: observation.position.forward_m, yM: -observation.position.right_m,
    measurementUpdatedAt: observation.captured_at_ms };
  return state;
}
