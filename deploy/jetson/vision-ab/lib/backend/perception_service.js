// Level 2 sensor output. This service never selects a drive mode or writes motors.
// Position is calibrated vessel FRD (forward/right/down, metres), never inferred
// from a monocular box or from a model's association ranking.
const SOURCES = ['mono', 'stereo'];
export const PERCEPTION_TARGETS = Object.freeze(['swimmer', 'swim_cap', 'vessel', 'face']);
const TARGETS = PERCEPTION_TARGETS;
const finite = value => typeof value === 'number' && Number.isFinite(value);
const identifier = value => typeof value === 'string' && /^[A-Za-z0-9][A-Za-z0-9_.:-]{0,127}$/.test(value);
// Frame IDs are opaque broker correlation keys, never filesystem paths.
const frameIdentifier = value => typeof value === 'string' && value.length > 0 && value.length <= 256
  && /^[A-Za-z0-9][A-Za-z0-9_.:/-]*$/.test(value) && !value.split('/').includes('..');
const failure = (statusCode, code, message) => ({ ok: false, statusCode, code, message });
const clone = value => structuredClone(value);

export class PerceptionService {
  constructor({ maxAgeMs = 500, maxFutureMs = 50, maxDistanceM = 100, maxImageSize = 16384, taskGuard = null } = {}) {
    if (![maxAgeMs, maxDistanceM, maxImageSize].every(value => finite(value) && value > 0)
        || !finite(maxFutureMs) || maxFutureMs < 0) throw new TypeError('Invalid perception limits');
    this.maxAgeMs = maxAgeMs;
    this.maxFutureMs = maxFutureMs;
    this.maxDistanceM = maxDistanceM;
    this.maxImageSize = maxImageSize;
    if (taskGuard !== null && typeof taskGuard !== 'function') throw new TypeError('Invalid task guard');
    this.taskGuard = taskGuard;
    this.channels = new Map();
    this.producers = new Map();
    this.depthProbe = null;
  }

  ingestDepthProbe(packet, now = Date.now()) {
    if (packet?.sensor_id !== 'stereo-front' || !identifier(packet.stream_epoch)
        || !Number.isSafeInteger(packet.sequence) || packet.sequence < 0 || !finite(packet.captured_at_ms)) {
      return failure(400, 'PERCEPTION_DEPTH_IDENTITY', 'Invalid depth producer, sequence or capture time');
    }
    const age = now - packet.captured_at_ms;
    if (age > this.maxAgeMs || age < -this.maxFutureMs) {
      return failure(422, 'PERCEPTION_DEPTH_TIME', 'Depth frame is stale or too far in the future');
    }
    const xyz = packet.xyz_camera_m;
    let distance = null, bearing = null;
    if (xyz !== null) {
      if (!Array.isArray(xyz) || xyz.length !== 3 || !xyz.every(finite) || xyz[2] <= 0
          || Math.hypot(...xyz) > this.maxDistanceM) {
        return failure(400, 'PERCEPTION_DEPTH_COORDINATES', 'Expected optical right/down/forward metres or null');
      }
      distance = Math.hypot(...xyz);
      bearing = Math.atan2(xyz[0], xyz[2]) * (180 / Math.PI);
    }
    const previous = this.depthProbe;
    if (previous && (packet.captured_at_ms <= previous.captured_at_ms
        || (packet.stream_epoch === previous.stream_epoch && packet.sequence <= previous.sequence)
        || (packet.stream_epoch !== previous.stream_epoch && now - previous.captured_at_ms <= this.maxAgeMs))) {
      return failure(409, 'PERCEPTION_DEPTH_ORDER', 'Older frame or active depth producer');
    }
    this.depthProbe = {
      sensor_id: packet.sensor_id, stream_epoch: packet.stream_epoch, sequence: packet.sequence,
      captured_at_ms: packet.captured_at_ms, frame: 'camera_optical_rdf',
      distance_m: distance, bearing_deg: bearing,
    };
    return { ok: true, sample: this.latestDepthProbe(now) };
  }

  latestDepthProbe(now = Date.now()) {
    if (!this.depthProbe) return null;
    const age = now - this.depthProbe.captured_at_ms;
    if (age > this.maxAgeMs || age < -this.maxFutureMs) return null;
    return { ...this.depthProbe, age_ms: Math.max(0, age) };
  }

  ingest(packet, now = Date.now()) {
    if (!finite(now) || !packet || packet.schema_version !== 1)
      return failure(400, 'PERCEPTION_SCHEMA', 'schema_version must be 1');
    if (!SOURCES.includes(packet.source) || !TARGETS.includes(packet.target_type)
        || !identifier(packet.sensor_id) || !identifier(packet.model_id) || !identifier(packet.stream_epoch)
        || !frameIdentifier(packet.frame_id) || !Number.isSafeInteger(packet.sequence) || packet.sequence < 0)
      return failure(400, 'PERCEPTION_IDENTITY', 'Invalid source, target, frame or producer identity');
    if ((packet.task_request_id != null || packet.task_generation != null)
        && (!identifier(packet.task_request_id) || !Number.isSafeInteger(packet.task_generation) || packet.task_generation < 0))
      return failure(400, 'PERCEPTION_TASK_IDENTITY', 'Invalid task request or generation');
    if (packet.source === 'stereo' && packet.track_id != null
        && (!identifier(packet.track_id) || packet.status !== 'detected'))
      return failure(400, 'PERCEPTION_TRACK_ID', 'Invalid measured stereo target identity');
    if (packet.source === 'stereo' && this.taskGuard) {
      const gate = this.taskGuard(packet, now);
      if (!gate?.ok) return gate || failure(409, 'PERCEPTION_TASK_REJECTED', 'Stereo task is unavailable');
    }
    if (!finite(packet.captured_at_ms) || packet.captured_at_ms <= 0)
      return failure(400, 'PERCEPTION_CLOCK', 'captured_at_ms must be a board-clock epoch timestamp');
    const age = now - packet.captured_at_ms;
    if (age < -this.maxFutureMs) return failure(422, 'PERCEPTION_FUTURE', 'Capture timestamp is in the future');
    if (age > this.maxAgeMs) return failure(422, 'PERCEPTION_STALE', 'Capture timestamp is stale');
    if (!['detected', 'no_target'].includes(packet.status))
      return failure(400, 'PERCEPTION_STATUS', 'status must be detected or no_target');
    const image = packet.image;
    if (!image || !Number.isInteger(image.width) || !Number.isInteger(image.height)
        || image.width < 1 || image.height < 1 || image.width > this.maxImageSize || image.height > this.maxImageSize)
      return failure(400, 'PERCEPTION_IMAGE', 'Original image dimensions are required');
    let bbox = null, confidence = null, position = null;
    if (packet.status === 'detected') {
      bbox = image.bbox_xyxy_px;
      if (!Array.isArray(bbox) || bbox.length !== 4 || !bbox.every(finite)
          || bbox[0] < 0 || bbox[1] < 0 || bbox[2] > image.width || bbox[3] > image.height
          || bbox[2] <= bbox[0] || bbox[3] <= bbox[1])
        return failure(400, 'PERCEPTION_BOX', 'Detected target needs one valid original-image xyxy box');
      if (!finite(packet.model_confidence) || packet.model_confidence < 0 || packet.model_confidence > 1)
        return failure(400, 'PERCEPTION_CONFIDENCE', 'model_confidence must be a probability in [0,1]');
      confidence = packet.model_confidence;
    } else if (image.bbox_xyxy_px != null || packet.model_confidence != null || packet.position != null) {
      return failure(400, 'PERCEPTION_NO_TARGET', 'no_target must clear box, confidence and position');
    }
    if (packet.selection_score != null && !finite(packet.selection_score))
      return failure(400, 'PERCEPTION_SELECTION', 'selection_score must be finite; it is not a probability');
    if (packet.source === 'mono' && (packet.position != null || packet.depth_m != null || packet.xyz_camera_m != null))
      return failure(400, 'PERCEPTION_MONO_RANGE', 'Monocular output cannot supply metric position');
    if (packet.depth_m != null || packet.xyz_camera_m != null)
      return failure(400, 'PERCEPTION_DIAGNOSTIC_SCHEMA', 'Optical coordinates belong in the diagnostics object');
    if (packet.source === 'stereo' && packet.position != null) {
      const p = packet.position;
      if (p.valid !== true && p.valid !== false)
        return failure(400, 'PERCEPTION_DEPTH', 'Depth validity must be explicit');
      if (p.valid) {
        if (packet.status !== 'detected' || p.frame !== 'body_frd' || !identifier(p.calibration_id)
            || ![p.forward_m, p.right_m, p.down_m].every(finite)
            || Math.hypot(p.forward_m, p.right_m, p.down_m) > this.maxDistanceM
            || Math.hypot(p.forward_m, p.right_m) <= 0)
          return failure(400, 'PERCEPTION_POSITION', 'Metric control requires calibrated finite body_frd coordinates');
        position = { valid: true, frame: 'body_frd', forward_m: p.forward_m,
          right_m: p.right_m, down_m: p.down_m, calibration_id: p.calibration_id };
      } else if ([p.forward_m, p.right_m, p.down_m].some(value => value != null)) {
        return failure(400, 'PERCEPTION_INVALID_DEPTH', 'Invalid depth must clear all metric coordinates');
      }
    }
    // A stream URL is only a same-origin reference. No remote URL is fetched here.
    if (packet.stream_path != null && (typeof packet.stream_path !== 'string'
        || !/^\/api\/perception\/streams\/[A-Za-z0-9_.-]+$/.test(packet.stream_path)))
      return failure(400, 'PERCEPTION_STREAM', 'stream_path must be a same-origin perception stream reference');
    let diagnostics = null;
    if (packet.diagnostics != null) {
      const d = packet.diagnostics;
      if (packet.source !== 'stereo' || packet.status !== 'detected' || d.frame !== 'camera_optical_rdf'
          || !Array.isArray(d.xyz_camera_m) || d.xyz_camera_m.length !== 3 || !d.xyz_camera_m.every(finite)
          || d.xyz_camera_m[2] <= 0 || !finite(d.depth_m) || d.depth_m <= 0)
        return failure(400, 'PERCEPTION_CAMERA_DIAGNOSTIC', 'Optical XYZ diagnostics require finite right/down/forward metres');
      diagnostics = { frame: 'camera_optical_rdf', xyz_camera_m: [...d.xyz_camera_m], depth_m: d.depth_m };
    }
    const key = `${packet.source}:${packet.target_type}`;
    const previous = this.channels.get(key);
    if (previous && previous.sensor_id !== packet.sensor_id && now - previous.captured_at_ms <= this.maxAgeMs)
      return failure(409, 'PERCEPTION_SENSOR_CONFLICT', 'This source and target already have a fresh producer');
    const producerKey = `${key}:${packet.sensor_id}`;
    const history = this.producers.get(producerKey);
    if (!history && this.producers.size >= 64) return failure(429, 'PERCEPTION_PRODUCER_LIMIT', 'Producer limit reached');
    if (history) {
      if (packet.captured_at_ms <= history.captured_at_ms || history.retired.has(packet.stream_epoch)
          || (packet.stream_epoch === history.stream_epoch && packet.sequence <= history.sequence))
        return failure(409, 'PERCEPTION_ORDER', 'Capture time must advance; old sequence or epoch replay rejected');
      if (packet.stream_epoch !== history.stream_epoch && history.retired.size >= 64)
        return failure(429, 'PERCEPTION_EPOCH_LIMIT', 'Producer epoch limit reached');
    }
    const observation = {
      schema_version: 1, sensor_id: packet.sensor_id, source: packet.source, target_type: packet.target_type,
      model_id: packet.model_id, stream_epoch: packet.stream_epoch, sequence: packet.sequence, captured_at_ms: packet.captured_at_ms,
      received_at_ms: now, frame_id: packet.frame_id, status: packet.status,
      image: { width: image.width, height: image.height, bbox_xyxy_px: bbox ? [...bbox] : null },
      ...(packet.source === 'stereo' && packet.track_id != null ? { track_id: packet.track_id } : {}),
      model_confidence: confidence, selection_score: packet.selection_score ?? null,
      ...(packet.status === 'no_target' && packet.selection_reason === 'ambiguous' ? { selection_reason: 'ambiguous' } : {}),
      position, depth_valid: position !== null, diagnostics, stream_path: packet.stream_path ?? null
    };
    if (packet.task_request_id != null) {
      observation.task_request_id = packet.task_request_id;
      observation.task_generation = packet.task_generation;
    }
    const retired = history?.retired || new Set();
    if (history && packet.stream_epoch !== history.stream_epoch) retired.add(history.stream_epoch);
    this.producers.set(producerKey, { stream_epoch: packet.stream_epoch, sequence: packet.sequence,
      captured_at_ms: packet.captured_at_ms, retired });
    this.channels.set(key, observation);
    return { ok: true, statusCode: 200, observation: clone(observation) };
  }

  hasObservation(source, target) {
    return this.channels.has(`${source}:${target}`);
  }

  latest(source, target, now = Date.now()) {
    const observation = this.channels.get(`${source}:${target}`);
    if (!observation || !finite(now) || now - observation.captured_at_ms > this.maxAgeMs
        || now - observation.captured_at_ms < -this.maxFutureMs) return null;
    if (observation.source === 'stereo' && this.taskGuard && !this.taskGuard(observation, now)?.ok) return null;
    return { ...clone(observation), age_ms: Math.max(0, now - observation.captured_at_ms) };
  }

  invalidate(source, target, sensorId) {
    const key = `${source}:${target}`;
    const observation = this.channels.get(key);
    if (!observation || (sensorId != null && observation.sensor_id !== sensorId)) return false;
    // Keep producer replay history: a worker failure must not reopen old frames.
    return this.channels.delete(key);
  }

  capabilities(now = Date.now()) {
    return Object.fromEntries(SOURCES.map(source => [source, Object.fromEntries(TARGETS.map(target => {
      const observation = this.latest(source, target, now);
      return [target, { available: observation !== null, detected: observation?.status === 'detected',
        position_available: observation?.position?.valid === true, sensor_id: observation?.sensor_id ?? null,
        model_id: observation?.model_id ?? null, age_ms: observation?.age_ms ?? null }];
    }))]));
  }

  state(now = Date.now()) {
    return { schema_version: 1, max_age_ms: this.maxAgeMs, capabilities: this.capabilities(now),
      observations: [...this.channels.values()].map(observation => this.latest(observation.source, observation.target_type, now)).filter(Boolean) };
  }
}

export function installPerceptionApi(app, service, { taskService = null, authorize = req =>
  ['127.0.0.1', '::1', '::ffff:127.0.0.1'].includes(req.socket?.remoteAddress) } = {}) {
  app.get('/api/perception/state', (_req, res) => res.set('Cache-Control', 'no-store').json({ success: true,
    data: { ...service.state(), depth_probe: service.latestDepthProbe(),
      ...(taskService ? { task: taskService.state() } : {}) } }));
  app.post('/api/perception/depth', (req, res) => {
    if (!authorize(req)) return res.status(403).json({ success: false, code: 'PERCEPTION_PRODUCER_FORBIDDEN', message: 'Board-local producer required' });
    const result = service.ingestDepthProbe(req.body);
    if (!result.ok) return res.status(result.statusCode).json({ success: false, code: result.code, message: result.message });
    return res.json({ success: true, data: result.sample });
  });
  app.post('/api/perception/observations', (req, res) => {
    if (!authorize(req)) return res.status(403).json({ success: false, code: 'PERCEPTION_PRODUCER_FORBIDDEN', message: 'Board-local producer required' });
    const result = service.ingest(req.body);
    if (!result.ok) return res.status(result.statusCode).json({ success: false, code: result.code, message: result.message });
    return res.json({ success: true, data: result.observation });
  });
}
