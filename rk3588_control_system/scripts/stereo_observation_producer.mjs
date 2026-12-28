// L2 reference adapter: measured camera RDF coordinates -> calibrated vessel FRD.
// No detector, depth estimator, frame capture or motor writer is hidden here.
import fs from 'node:fs';
import readline from 'node:readline';
import { randomUUID } from 'node:crypto';
import { pathToFileURL } from 'node:url';
import { spawn } from 'node:child_process';
import { PerceptionService, PERCEPTION_TARGETS } from '../backend/perception_service.js';
import { resolveStereoVisualModel } from '../backend/visual_model_registry.js';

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

// The upstream process performs real acquisition/inference/depth and explicitly
// echoes the task it processed. Never relabel an old result as the new target.
export class StereoTaskAdapter {
  constructor({ calibration, sensorId, streamEpoch = randomUUID(), post, writeTask, clock = Date.now }) {
    this.calibration = calibration == null ? null : validateCalibration(calibration);
    this.sensorId = sensorId;
    this.streamEpoch = streamEpoch;
    this.post = post;
    this.writeTask = writeTask;
    this.clock = clock;
    this.validator = new PerceptionService();
    this.sequence = 0;
    this.task = null;
    this.loaded = null;
  }
  acceptTask(task) {
    if (!task || typeof task.request_id !== 'string' || !Number.isSafeInteger(task.generation)
        || (task.target_type !== null && !PERCEPTION_TARGETS.includes(task.target_type))) throw new Error('Invalid stereo task');
    // Manual depth leases deliberately do not change the control generation.
    if (task.manual_points_since_ms != null && (task.target_type !== null ||
        !finite(task.manual_points_since_ms) || task.manual_points_since_ms <= 0))
      throw new Error('Invalid manual depth lease');
    if (this.task?.request_id === task.request_id && this.task.generation === task.generation &&
        this.task.manual_points_since_ms === task.manual_points_since_ms) return false;
    this.task = { ...task };
    this.loaded = null;
    this.handshake = { pending: [], busy: false, retryAt: 0, delay: 250 };
    this.writeTask({ type: 'task', ...task });
    return true;
  }
  // The worker emits each state only once. Replay only unconfirmed ACKs, in
  // order, on successful polls of this same task. Never reissue a camera task.
  async flushAcks() {
    const h = this.handshake;
    if (!h || h.busy || !h.pending.length || this.clock() < h.retryAt) return;
    h.busy = true;
    try {
      while (this.handshake === h && h.pending.length) {
        const ack = h.pending[0];
        try {
          await this.post('/api/perception/task/ack', ack);
        } catch (error) {
          if (this.handshake !== h) return;
          const permanent = error.status >= 400 && error.status < 500 && ![408, 429].includes(error.status);
          h.retryAt = permanent ? Infinity : this.clock() + h.delay;
          h.delay = Math.min(h.delay * 2, 5000);
          throw error;
        }
        if (this.handshake !== h) return;
        h.pending.shift();
        h.retryAt = 0;
        h.delay = 250;
        this.loaded = { state: ack.state, model_id: ack.model_id };
      }
    } finally { h.busy = false; }
  }
  async consume(message) {
    const task = this.task;
    if (!task?.target_type || message?.request_id !== task.request_id || message.generation !== task.generation
        || message.target_type !== task.target_type) return { accepted: false, reason: 'retired_task' };
    if (task.model_id && message.model_id != null && message.model_id !== task.model_id)
      return { accepted: false, reason: 'wrong_requested_model' };
    if (message.type === 'ack') {
      const ack = { request_id: task.request_id, generation: task.generation, target_type: task.target_type,
        sensor_id: this.sensorId, stream_epoch: this.streamEpoch, model_id: message.model_id ?? null,
        state: message.state, reason: message.reason };
      const h = this.handshake;
      const previous = h.pending.at(-1)?.state ?? this.loaded?.state;
      if (!['loading', 'ready', 'error'].includes(ack.state) || previous === 'error'
          || previous === ack.state || (previous && ack.state === 'loading')
          || (task.model_id && !previous && ack.state !== 'loading'))
        return { accepted: false, reason: 'out_of_order_ack' };
      h.pending.push(ack);
      await this.flushAcks();
      if (this.task !== task) return { accepted: false, reason: 'retired_task' };
      return h.pending.includes(ack) ? { accepted: false, reason: 'ack_pending' } : { accepted: true, type: 'ack' };
    }
    if (message.type !== 'observation' || this.handshake.pending.length
        || this.loaded?.state !== 'ready' || message.model_id !== this.loaded.model_id)
      return { accepted: false, reason: 'model_not_acknowledged' };
    if (!Number.isFinite(message.captured_at_ms) || message.captured_at_ms < task.requested_at_ms)
      return { accepted: false, reason: 'frame_predates_task' };
    const packet = stereoPacket(message, this.calibration, { sensorId: this.sensorId, modelId: message.model_id,
      targetType: task.target_type, streamEpoch: this.streamEpoch, sequence: this.sequence++,
      taskRequestId: task.request_id, taskGeneration: task.generation });
    const checked = this.validator.ingest(packet, this.clock());
    if (!checked.ok) throw new Error(`${checked.code}: ${checked.message}`);
    await this.post('/api/perception/observations', packet);
    return { accepted: this.task === task, type: 'observation', packet };
  }
}

export async function runTaskAdapter(options) {
  const endpoint = new URL(options['task-server']);
  if (endpoint.protocol !== 'http:' || !['127.0.0.1', '[::1]'].includes(endpoint.hostname)
      || endpoint.pathname !== '/' || endpoint.username || endpoint.password || endpoint.search || endpoint.hash)
    throw new Error('Task server must be a loopback HTTP origin');
  if (!options.upstream || !options.sensor) throw new Error('Task mode requires sensor and upstream');
  const calibration = options.calibration ? validateCalibration(JSON.parse(fs.readFileSync(options.calibration, 'utf8'))) : null;
  if (!calibration) console.error('Stereo mount calibration unavailable; publishing optical diagnostics only');
  const child = spawn(options.upstream, options['upstream-arg'] || [], { stdio: ['pipe', 'pipe', 'inherit'], shell: false });
  let stopped = false, polling = false, pollTimer;
  const jsonRequest = async (path, body) => {
    const response = await fetch(new URL(path, endpoint), { method: body ? 'POST' : 'GET',
      ...(body ? { headers: { 'content-type': 'application/json' }, body: JSON.stringify(body) } : {}),
      signal: AbortSignal.timeout(2000), redirect: 'error' });
    const result = await response.json();
    if (!response.ok || result.success !== true)
      throw Object.assign(new Error(result.code || `HTTP ${response.status}`), { status: response.status });
    return result.data;
  };
  const adapter = new StereoTaskAdapter({ calibration, sensorId: options.sensor, post: jsonRequest,
    writeTask: task => {
      const model = options['model-root'] && task.target_type
        ? resolveStereoVisualModel(task.target_type, { projectRoot: options['model-root'] }) : undefined;
      child.stdin.write(JSON.stringify({ ...task, model }) + '\n');
    } });
  let lastPoll = performance.now();
  let probeSequence = 0;
  let workerError = null;
  child.on('error', error => { workerError = error; });
  child.stdin.on('error', error => { workerError = error; });
  const poll = async () => {
    if (stopped || polling) return;
    polling = true;
    try {
      const task = await jsonRequest('/api/perception/task');
      if (stopped) return;
      const changed = adapter.acceptTask(task);
      lastPoll = performance.now();
      if (!changed) await adapter.flushAcks();
    } catch (error) {
      // A lost backend cannot leave a targeting camera running forever.
      // A new poll must perform the normal loading/ready handshake again.
      if (!stopped && (adapter.task?.target_type || adapter.task?.manual_points_since_ms != null)
          && performance.now() - lastPoll >= 3000) {
        adapter.acceptTask({ request_id: randomUUID(), generation: 0, target_type: null,
          model_id: null, requested_at_ms: Date.now(), owners: [] });
      }
      console.error('Stereo task poll: ' + error.message);
    }
    finally { polling = false; }
  };
  try {
    await poll();
    pollTimer = setInterval(() => { void poll(); }, 250);
    for await (const line of readline.createInterface({ input: child.stdout, crlfDelay: Infinity })) {
      if (!line.trim()) continue;
      try {
        const sample = JSON.parse(line);
        if (sample.type === 'depth_probe') {
          await jsonRequest('/api/perception/depth', {
            sensor_id: options.sensor, stream_epoch: adapter.streamEpoch, sequence: probeSequence++,
            captured_at_ms: sample.captured_at_ms, xyz_camera_m: sample.xyz_camera_m
          });
        } else await adapter.consume(sample);
      }
      catch (error) { console.error('Stereo result rejected: ' + error.message); }
    }
    if (workerError) throw workerError;
    throw new Error('Stereo upstream exited');
  } finally {
    stopped = true;
    clearInterval(pollTimer);
    child.stdin.end();
    child.kill();
    if (adapter.task?.target_type && adapter.loaded) {
      try { await jsonRequest('/api/perception/task/ack', { ...adapter.task, sensor_id: adapter.sensorId,
        stream_epoch: adapter.streamEpoch, model_id: adapter.loaded.model_id, state: 'error', reason: 'upstream_exited' }); }
      catch { /* Task may already have been released or replaced. */ }
    }
  }
}

export async function main(args = process.argv.slice(2)) {
  if (args.includes('--help')) {
    console.log('Offline: --calibration measured.json --sensor stereo-front --model pink_cap_v1 --target swim_cap < measured.ndjson');
    console.log('Live: --task-server http://127.0.0.1:3000 --sensor stereo-front --upstream python3 --upstream-arg actual_stereo_worker.py [--calibration measured.json] [--model-root project-directory]');
    console.log('Without measured mount calibration only optical diagnostics and 2D detections are published.');
    console.log('Live upstream reads task NDJSON and returns loading/ready ack then measured observations carrying the same request_id, generation, target_type and model_id. No inference is simulated.');
    return;
  }
  const options = {};
  for (let i = 0; i < args.length; i += 2) {
    if (!['--calibration', '--sensor', '--model', '--target', '--send', '--task-server', '--upstream', '--upstream-arg', '--model-root'].includes(args[i]) || !args[i + 1]) throw new Error('Invalid option; use --help');
    const key = args[i].slice(2);
    if (key === 'upstream-arg') (options[key] ||= []).push(args[i + 1]);
    else options[key] = args[i + 1];
  }
  if (options['task-server']) return runTaskAdapter(options);
  if (options.send) throw new Error('Live publishing requires --task-server and an upstream task-aware worker; use --help');
  if (!options.calibration || !options.sensor || !options.model || !PERCEPTION_TARGETS.includes(options.target))
    throw new Error('Explicit calibration, sensor, model and target are required; use --help');
  const calibration = validateCalibration(JSON.parse(fs.readFileSync(options.calibration, 'utf8')));
  const streamEpoch = randomUUID(), validator = new PerceptionService();
  let sequence = 0;
  for await (const line of readline.createInterface({ input: process.stdin, crlfDelay: Infinity })) {
    if (!line.trim()) continue;
    const packet = stereoPacket(JSON.parse(line), calibration, { sensorId: options.sensor, modelId: options.model,
      targetType: options.target, streamEpoch, sequence: sequence++ });
    const checked = validator.ingest(packet);
    if (!checked.ok) throw new Error(`${checked.code}: ${checked.message}`);
    console.log(JSON.stringify(packet));
  }
}

if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) {
  main().catch(error => { console.error(error.message); process.exitCode = 1; });
}
