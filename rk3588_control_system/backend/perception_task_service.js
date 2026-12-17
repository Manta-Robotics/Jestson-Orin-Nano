import { randomUUID } from 'node:crypto';
import { PERCEPTION_TARGETS } from './perception_service.js';

const id = value => typeof value === 'string' && /^[A-Za-z0-9][A-Za-z0-9_.:-]{0,127}$/.test(value);
const fail = (code, message, statusCode = 409) => ({ ok: false, statusCode, code, message });
const error = (code, message, statusCode = 409) => Object.assign(new Error(message), { code, statusCode });
const local = req => ['127.0.0.1', '::1', '::ffff:127.0.0.1'].includes(req.socket?.remoteAddress);

// One desired stereo target. Gimbal model ownership is deliberately separate.
export class PerceptionTaskService {
  constructor({ perception, clock = Date.now,
    resolveModel = target => ({ modelId: target === 'swim_cap' ? 'pink_cap_v1' : target }) } = {}) {
    if (!perception?.latest || !perception?.invalidate) throw new TypeError('Perception service required');
    this.perception = perception;
    this.clock = clock;
    this.resolveModel = resolveModel;
    this.demands = new Map();
    this.generation = 0;
    this.requestId = randomUUID();
    this.target = null;
    this.modelId = null;
    this.requestedAt = this.clock();
    this.loaded = null;
    this.retiredWorkers = new Set();
  }

  clearObservations() {
    for (const target of PERCEPTION_TARGETS) this.perception.invalidate('stereo', target);
  }

  setDemand(owner, target) {
    if (!id(owner) || (target !== null && !PERCEPTION_TARGETS.includes(target)))
      throw error('PERCEPTION_TASK_DEMAND', 'Invalid stereo owner or target', 400);
    if (target !== null && [...this.demands].some(([name, selected]) => name !== owner && selected !== target))
      throw error('PERCEPTION_TASK_CONFLICT', '另一模块正在使用不同的双目目标，请先停止该模块');
    if (target !== null && !this.demands.has(owner) && this.demands.size >= 16)
      throw error('PERCEPTION_TASK_OWNER_LIMIT', 'Stereo owner limit reached', 429);
    const demands = new Map(this.demands);
    if (target === null) demands.delete(owner);
    else demands.set(owner, target);
    const next = demands.values().next().value ?? null;
    const modelId = next ? this.resolveModel(next)?.modelId : null;
    if (next && !id(modelId)) throw error('PERCEPTION_TASK_MODEL', 'Target registry must provide a stable modelId', 400);
    this.demands = demands;
    if (next !== this.target || modelId !== this.modelId) {
      this.clearManualPoints();
      this.target = next;
      this.modelId = modelId;
      this.generation += 1;
      this.requestId = randomUUID();
      this.requestedAt = this.clock();
      this.loaded = null;
      this.retiredWorkers.clear();
      this.clearObservations();
    }
    return this.state();
  }
  request(owner, target) { return this.setDemand(owner, target); }
  release(owner) { return this.setDemand(owner, null); }

  // Temporary coordinates never create a perception owner, advance generation
  // or admit observations. A real task supersedes them until a new explicit click.
  clearManualPoints() { this.pointsLease = null; }

  manualPoints() {
    if (this.target || this.pointsLease?.until <= performance.now()) this.clearManualPoints();
    return this.pointsLease;
  }

  setManualPoints(action, id) {
    const lease = this.manualPoints();
    if (action === 'stop') {
      if (lease?.id === id) this.clearManualPoints();
      return true;
    }
    if (this.target) return false;
    if (action === 'start') {
      this.pointsLease = { id, since: this.clock(), until: performance.now() + 5000 };
      return true;
    }
    if (action !== 'renew' || lease?.id !== id) return false;
    lease.until = performance.now() + 5000;
    return true;
  }

  getTask() {
    const manual = this.manualPoints();
    return { schema_version: 1, request_id: this.requestId, generation: this.generation,
      ...(manual ? { manual_points_since_ms: manual.since } : {}),
      target_type: this.target, model_id: this.modelId, owners: [...this.demands.keys()], requested_at_ms: this.requestedAt };
  }

  ack(value, now = this.clock()) {
    if (!value || !this.target || value.request_id !== this.requestId || value.generation !== this.generation
        || value.target_type !== this.target) return fail('PERCEPTION_TASK_STALE', 'Task request, generation or target changed');
    if (!['loading', 'ready', 'error'].includes(value.state) || !id(value.sensor_id) || !id(value.stream_epoch)
        || (value.state === 'ready' ? !id(value.model_id) : value.model_id != null && !id(value.model_id)))
      return fail('PERCEPTION_TASK_ACK', 'Invalid worker acknowledgement', 400);
    if (value.model_id != null && value.model_id !== this.modelId)
      return fail('PERCEPTION_TASK_MODEL', 'Acknowledged model does not match the requested model');
    const worker = `${value.sensor_id}/${value.stream_epoch}`;
    if (this.retiredWorkers.has(worker)) return fail('PERCEPTION_TASK_WORKER_RETIRED', 'Worker epoch was retired');
    const previousWorker = this.loaded ? `${this.loaded.sensor_id}/${this.loaded.stream_epoch}` : null;
    if (value.state !== 'loading' && worker !== previousWorker)
      return fail('PERCEPTION_TASK_LOADING_REQUIRED', 'Worker must acknowledge loading before readiness');
    if (value.state === 'ready' && this.loaded?.state === 'ready' && value.model_id !== this.loaded.model_id)
      return fail('PERCEPTION_TASK_MODEL_CHANGED', 'A changed model requires a loading acknowledgement');
    if (previousWorker && worker !== previousWorker) this.retiredWorkers.add(previousWorker);
    if (value.state !== 'ready' || worker !== previousWorker) this.clearObservations();
    this.loaded = { target_type: this.target, sensor_id: value.sensor_id, stream_epoch: value.stream_epoch,
      model_id: value.model_id ?? null, state: value.state, acknowledged_at_ms: now,
      reason: typeof value.reason === 'string' ? value.reason.slice(0, 160) : null };
    return { ok: true, statusCode: 200, task: this.state(now) };
  }

  guardObservation(packet) {
    if (packet.source !== 'stereo') return { ok: true };
    if (!this.target || packet.task_request_id !== this.requestId || packet.task_generation !== this.generation
        || packet.target_type !== this.target) return fail('PERCEPTION_TASK_STALE', 'Observation does not match the current stereo task');
    if (this.loaded?.state !== 'ready') return fail('PERCEPTION_TASK_NOT_LOADED', 'Current stereo model has not acknowledged readiness');
    if (packet.model_id !== this.loaded.model_id || packet.sensor_id !== this.loaded.sensor_id
        || packet.stream_epoch !== this.loaded.stream_epoch)
      return fail('PERCEPTION_TASK_PRODUCER', 'Observation does not match the acknowledged model and worker');
    if (!Number.isFinite(packet.captured_at_ms) || packet.captured_at_ms < this.requestedAt)
      return fail('PERCEPTION_TASK_OLD_FRAME', 'Frame predates this task request');
    return { ok: true };
  }

  state(now = this.clock()) {
    const observation = this.target ? this.perception.latest('stereo', this.target, now) : null;
    const live = Boolean(observation && this.guardObservation(observation).ok);
    const acknowledged = this.loaded?.state === 'ready';
    const ready = Boolean(acknowledged && live);
    const state = !this.target ? 'idle' : !this.loaded ? 'requested'
      : this.loaded.state === 'ready' ? ready ? 'ready' : 'awaiting_data' : this.loaded.state;
    return { ...this.getTask(), desired_target: this.target, desired_model_id: this.modelId,
      loaded_target: acknowledged ? this.loaded.target_type : null,
      state, worker_state: this.loaded?.state ?? null, loaded: this.loaded ? { ...this.loaded } : null,
      ready, observation_ready: live, position_ready: Boolean(live && observation.status === 'detected' && observation.position?.valid),
      reason: !this.target ? null : this.loaded?.reason || (ready ? null : !this.loaded ? 'worker_pending'
        : acknowledged ? (this.perception.hasObservation?.('stereo', this.target) ? 'observation_expired' : 'awaiting_live_observation')
        : this.loaded.state === 'error' ? 'worker_error' : 'model_loading') };
  }
  status(now) { return this.state(now); }
}

export function installPerceptionTaskApi(app, service, { authorize = local } = {}) {
  const guard = (req, res) => authorize(req) || (res.status(403).json({ success: false,
    code: 'PERCEPTION_PRODUCER_FORBIDDEN', message: 'Board-local worker required' }), false);
  app.get('/api/perception/task', (req, res) => {
    if (guard(req, res)) res.json({ success: true, data: service.getTask() });
  });
  app.post('/api/perception/task/ack', (req, res) => {
    if (!guard(req, res)) return;
    const result = service.ack(req.body);
    if (!result.ok) return res.status(result.statusCode).json({ success: false, code: result.code, message: result.message });
    return res.json({ success: true, data: result.task });
  });
}
