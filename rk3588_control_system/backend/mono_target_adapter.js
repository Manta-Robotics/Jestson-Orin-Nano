export function measuredMonoTargetTime(target, frame, { now = Date.now(),
  monotonicMs = Number(process.hrtime.bigint()) / 1e6, maxAgeMs = 500 } = {}) {
  if (target?.coasting === true || frame?.state !== 'detected' || !target?.frame_id
    || target.frame_id !== frame.frame_id || target.obs_ns !== frame.obs_ns || frame.time_kind !== 'host_decode') return null;
  const ageMs = monotonicMs - Number(frame.obs_ns) / 1e6;
  return Number.isFinite(ageMs) && ageMs >= 0 && ageMs <= maxAgeMs ? now - ageMs : null;
}

// Attach model selection to its own measured source frame, never a smoothed or
// coasted TARGET box. The two line protocols must refer to exactly the same frame.
export function monoTargetObservation(target, frame, { mode, sensorId = 'gimbal',
  now = Date.now(), monotonicMs = Number(process.hrtime.bigint()) / 1e6 } = {}) {
  if (!['swimmer', 'swim_cap', 'vessel'].includes(mode) || target?.coasting === true || frame?.state !== 'detected'
    || frame.detector !== mode || !target.frame_id || target.frame_id !== frame.frame_id
    || !frame.stream_epoch || !Number.isSafeInteger(frame.source_sequence)
    || frame.time_kind !== 'host_decode' || target.obs_ns !== frame.obs_ns) return null;
  const width = target.frame_w, height = target.frame_h;
  const capturedAt = measuredMonoTargetTime(target, frame, { now, monotonicMs });
  if (![width, height].every(v => Number.isInteger(v) && v > 0)
    || capturedAt === null) return null;
  const selected = frame.selected_id != null ? frame.targets?.find(item => item.id === frame.selected_id)
    : frame.targets?.[frame.selected_index ?? -1];
  if (!selected || ![selected.x, selected.y, selected.w, selected.h, selected.confidence].every(Number.isFinite)) return null;
  return { schema_version: 1, source: 'mono', sensor_id: sensorId, target_type: mode,
    model_id: target.model_id || (mode === 'swim_cap' ? 'pink_cap_v1' : mode), stream_epoch: frame.stream_epoch,
    frame_id: frame.frame_id, sequence: frame.source_sequence, captured_at_ms: capturedAt,
    status: 'detected', model_confidence: selected.confidence,
    image: { width, height, bbox_xyxy_px: [selected.x * width, selected.y * height,
      Math.min(width, (selected.x + selected.w) * width), Math.min(height, (selected.y + selected.h) * height)] }, position: null };
}
