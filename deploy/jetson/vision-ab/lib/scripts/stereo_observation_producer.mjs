const finite = value => typeof value === 'number' && Number.isFinite(value);

export function validateCalibration(value) {
  const r = value?.rotation_body_from_camera, t = value?.translation_body_m;
  if (!value?.calibration_id || !Array.isArray(r) || r.length !== 3
      || r.some(row => !Array.isArray(row) || row.length !== 3 || !row.every(finite))
      || !Array.isArray(t) || t.length !== 3 || !t.every(finite))
    throw new Error('Provide measured calibration_id, 3x3 rotation_body_from_camera and translation_body_m');
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) {
    const dot = r[i].reduce((sum, v, k) => sum + v * r[j][k], 0);
    if (Math.abs(dot - (i === j ? 1 : 0)) > 1e-4) throw new Error('Calibration rotation must be orthonormal');
  }
  const determinant = r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1])
    - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
    + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]);
  if (Math.abs(determinant - 1) > 1e-4) throw new Error('Calibration rotation must be right handed');
  return value;
}

export function stereoPacket(sample, calibration, { sensorId, modelId, targetType, streamEpoch, sequence,
  taskRequestId, taskGeneration }) {
  if (calibration != null) validateCalibration(calibration);
  if (!sample || !['detected', 'no_target'].includes(sample.status)) throw new Error('A measured detected/no_target frame is required');
  const packet = { schema_version: 1, source: 'stereo', sensor_id: sensorId, model_id: modelId,
    target_type: targetType, stream_epoch: streamEpoch, sequence,
    // Preserve acquisition time. Receipt or publication time cannot renew old data.
    captured_at_ms: sample.captured_at_ms, frame_id: sample.frame_id, status: sample.status,
    image: { width: sample.image?.width, height: sample.image?.height,
      bbox_xyxy_px: sample.status === 'detected' ? sample.image?.bbox_xyxy_px : null },
    model_confidence: sample.status === 'detected' ? sample.model_confidence : null, position: null };
  if (sample.status === 'detected' && sample.track_id != null) packet.track_id = sample.track_id;
  if (sample.status === 'no_target' && sample.selection_reason === 'ambiguous') packet.selection_reason = 'ambiguous';
  if (taskRequestId != null) {
    packet.task_request_id = taskRequestId;
    packet.task_generation = taskGeneration;
  }
  if (sample.status === 'detected' && sample.depth_valid === true) {
    const xyz = sample.xyz_camera_m;
    if (!Array.isArray(xyz) || xyz.length !== 3 || !xyz.every(finite) || xyz[2] <= 0)
      throw new Error('Valid depth requires measured camera RDF xyz with positive forward Z');
    packet.diagnostics = { frame: 'camera_optical_rdf', xyz_camera_m: [...xyz], depth_m: xyz[2] };
    if (calibration != null) {
      const body = calibration.rotation_body_from_camera.map((row, i) =>
        row.reduce((sum, value, j) => sum + value * xyz[j], calibration.translation_body_m[i]));
      packet.position = { valid: true, frame: 'body_frd', forward_m: body[0], right_m: body[1],
        down_m: body[2], calibration_id: calibration.calibration_id };
    }
  }
  return packet;
}

