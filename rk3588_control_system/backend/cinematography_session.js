// One owner for the policy, its swimmer tracker and both hardware outputs.
import { randomUUID } from 'node:crypto';
import { missingPosition } from './follow_acquisition.js';
import { unavailableCinemaScene } from './cinematography_scene.js';

const monoMs = () => Number(process.hrtime.bigint()) / 1e6;
const DECISION_MAX_AGE_MS = 1000;
const FRAME_PERIOD_MS = 200; // 5 Hz, independent of 50 ms supervisor jitter
const STARTUP_MS = 45000;
const RECOVERY_MS = 1000; // Absolute neutral interval. Never renews a decision or drive lease.
const TRANSIENT = new Set(['gimbal_age','camera_timeout','decision_age','observation_gap','worker_timeout']);

export function selectedSwimmer(result) {
  if (result?.state !== 'detected' || !Array.isArray(result.targets)) return null;
  const target = result.selected_id != null
    ? result.targets.find(item => item.id === result.selected_id)
    : result.targets[result.selected_index ?? -1];
  if (!target || ![target.x,target.y,target.w,target.h,target.confidence].every(Number.isFinite)
    || target.x < 0 || target.y < 0 || target.w <= 0 || target.h <= 0
    || target.x + target.w > 1.000001 || target.y + target.h > 1.000001
    || target.confidence < 0 || target.confidence > 1) return null;
  return { x1: target.x, y1: target.y, x2: Math.min(1,target.x+target.w),
    y2: Math.min(1,target.y+target.h), confidence: target.confidence };
}

export class CinematographySession {
  constructor(board) {
    this.board = board;
    this.phase = 'idle';
    this.visual = board.defaultVisionEnabled !== false;
    this.visionTarget = 'swimmer';
    this.generation = 0;
    this.lastReason = null;
    this.targetState = 'idle';
    this.clock = board.clock || monoMs;
    this.sceneTrail = [];
    this.sceneKey = null;
  }
  get active() { return this.phase === 'starting' || this.phase === 'running' || this.phase === 'paused'; }
  get canLeadWithBeacon() {
    return !this.visual && !this.recovery && this.phase === 'starting' && !this.awaitingWorker && !this.waitingReason
      && this.acquiredCamera && this.cameraReady && !this.execution && !this.decision
      && this.lastDriveTick === null && this.clock() - this.startedAt <= STARTUP_MS;
  }
  resumeBlocker() {
    return this.board.blocker(true) || this.board.acquiring?.() ||
      (!this.ready || !this.cameraReady ? '等待策略和相机就绪' : null);
  }
  visionTargets() {
    const modes = this.board.visionTargets?.() || {};
    return Object.fromEntries(['swimmer', 'swim_cap', 'vessel'].map(target => {
      const entry = modes[target];
      const available = typeof entry === 'object' ? entry.available === true : target === 'swimmer' ? entry !== false : entry === true;
      return [target, { available, reason: available ? null : entry?.reason || '视觉模型待配置或下载' }];
    }));
  }
  sceneState() {
    const scene = this.board.scene?.() ?? (this.active ? this.execution?.scene : null);
    if (!scene) return { ...unavailableCinemaScene(this.active ? (this.visual ? 'awaiting_stereo' : 'awaiting_uwb') : 'inactive',
      this.visual ? 'stereo_relative' : 'uwb_relative'), age_ms: null };
    const now = Date.now(), at = scene.sample_at_ms;
    const ageMs = Number.isFinite(at) && at > 0 && at <= now ? now - at : null;
    const live = scene.status === 'live' && ageMs !== null && ageMs <= (this.board.sceneMaxAgeMs ?? 1000);
    const gimbalAt = scene.gimbal?.sample_at_ms;
    const gimbalAgeMs = Number.isFinite(gimbalAt) && gimbalAt > 0 ? Math.max(0, now - gimbalAt) : null;
    const gimbalLive = live && scene.gimbal?.valid === true && gimbalAgeMs !== null
      && gimbalAgeMs <= (this.board.gimbalMaxAgeMs ?? 300);
    this.rememberScene(live ? scene : null);
    return {
      ...scene, status: live ? 'live' : 'unavailable',
      reason: live ? null : scene.reason || (this.visual ? 'stereo_stale' : 'uwb_stale'), age_ms: ageMs,
      boat: live ? scene.boat : { north_m: null, east_m: null, heading_deg: null },
      swimmer: live ? scene.swimmer : { north_m: null, east_m: null },
      trail: this.sceneTrail.slice(),
      gimbal: gimbalLive ? { ...scene.gimbal, age_ms: gimbalAgeMs } :
        { valid: false, yaw_relative_deg: null, pitch_deg: null, sample_at_ms: gimbalAt ?? null, age_ms: gimbalAgeMs }
    };
  }
  rememberScene(scene) {
    // Vessel axes rotate with the hull when heading is unavailable.
    // Keep history only in a consistent north/east frame.
    const key = scene?.status === 'live' && scene.frame === 'boat_origin_ne' ? scene.source : null;
    if (key !== this.sceneKey) {
      this.sceneTrail = [];
      this.sceneKey = key;
    }
    if (!key || !Number.isFinite(scene.swimmer?.north_m) || !Number.isFinite(scene.swimmer?.east_m)
      || !Number.isFinite(scene.sample_at_ms) || scene.sample_at_ms <= (this.sceneTrail.at(-1)?.at_ms ?? -Infinity)) return;
    this.sceneTrail.push({ at_ms: scene.sample_at_ms, ...scene.swimmer });
    if (this.sceneTrail.length > 60) this.sceneTrail.shift();
  }
  state() {
    // One consistent registry snapshot per response. Never cache across requests.
    const targets = this.visionTargets();
    const model = targets[this.visionTarget];
    const blocker = this.active ? null : this.board.blocker() || (this.visual && !model.available ? model.reason : null);
    const paused = this.phase === 'paused';
    const resumeBlocker = paused ? this.resumeBlocker() : null;
    return {...this.recoveryState(), available:true, state:this.phase, mode:this.active?'ppo':null,
      can_resume:paused && !resumeBlocker, resume_blocker:resumeBlocker, pause_id:paused ? this.pauseId : null,
      elapsed_ms:this.active ? Math.round(this.clock()-this.launchAt) : 0, policy_ready:!!this.ready,
      intent_id:this.decision?.intentId ?? null, waiting:!!this.waitingReason,
      intent_continued:this.decision?.event ? this.decision.event === 'continue' : null,
      modes:['ppo'],
      p_enabled:this.visual, vision_target:this.visionTarget, vision_targets:targets,
      perception_task:this.board.perceptionTask?.() ?? null,
      gimbal_model:this.board.gimbalModel?.(this.visionTarget) ?? null,
      position_source:this.visual ? 'stereo' : 'uwb', gimbal_tracking_source:this.visual ? 'mono' : 'uwb',
      scene:this.sceneState(), can_set_p:!paused && this.phase !== 'starting',
      target_state:this.targetState, intent_mode:this.decision?.mode.toUpperCase() ?? null,
      executed_mode:this.execution?.executedMode?.toUpperCase() ?? null,
      execution_intent:this.execution?.executedIntent ?? null,
      coordination:this.execution?.coordination ?? null,
      drive_gate:this.execution?.reverseBlocked ? 'reverse_blocked' : this.execution?.drive?.gate ?? null,
      arc_active:!this.execution?.reverseBlocked && this.execution?.drive?.arcActive === true,
      target_distance_m:this.execution?.distanceM ?? null,
      uwb_distance_m:this.visual ? null : this.execution?.distanceM ?? null, gimbal_source:this.active ? this.gimbalSource : null,
      policy_version:this.version || null, reason: this.lastReason || this.waitingReason || blocker ||
        (this.execution?.reason === 'holding_distance' ? 'holding_distance' : null) ||
        (this.execution?.reverseBlocked ? '倒退请求已拦截，推进器保持静止' : null),
      can_start:!this.active && !blocker, can_stop:this.active};
  }
  openResources() {
    const generation = this.generation;
    this.board.prepare?.(this.visual, this.visionTarget);
    const spawnedAt = this.clock();
    this.policy = this.board.openPolicy({
      ready: (version, runtime) => {
        if (generation !== this.generation) return;
        const at = this.clock();
        if (at-this.launchAt > STARTUP_MS) return this.stop('策略准备超时', 'startup_timeout', runtime);
        this.version = version;
        this.ready = true;
        if (runtime) this.board.event('policy_ready', {reason: runtime.device, runtime,
          spawn_to_ready_ms: Math.round(at-spawnedAt), click_to_ready_ms: Math.round(at-this.launchAt)});
      },
      sample: sample => this.receive(sample, generation),
      error: (message, runtime) => {
        if (generation === this.generation) this.stop(message, 'policy', runtime);
      }
    });
    this.acquiredCamera = true;
    this.cameraReady = this.board.camera(this.visual, this.visionTarget) !== false;
  }
  start({mode} = {}) {
    // Reject legacy selections before taking ownership of any actuator.
    if (mode != null && mode !== 'ppo') throw new Error('自主运镜仅支持 PPO');
    const reason = this.board.blocker();
    if (this.active || reason) throw new Error(reason || '运镜已经启动');
    if (this.visual) {
      const target = this.visionTargets()[this.visionTarget];
      if (!target.available) throw new Error(target.reason);
    }
    this.phase = 'starting';
    this.lastReason = null;
    this.acquiredCamera = false;
    this.version = null;
    this.launchAt = this.clock();
    this.lastSupervisorAt = this.lastTimingCostMs = null;
    this.hasRun = false;
    this.clearObservation();
    ++this.generation;
    try {
      this.board.neutral('cinema_start');
      // An old process can still own GPU allocations after kill() returns.
      // Keep the start cancelable and under the original readiness deadline.
      this.awaitingWorker = Boolean(this.retiring);
      if (!this.awaitingWorker) this.openResources();
      this.timer = setInterval(() => this.tick(), 50);
      this.timer.unref?.();
      this.board.event('start', {mode:'ppo', visual:this.visual, vision_target:this.visionTarget});
    } catch (error) {
      this.stop(error.message, 'startup');
      throw error;
    }
  }
  clearObservation() {
    this.recovery = this.lastRecovery = null;
    this.pauseId = null;
    this.waitingReason = null;
    this.resumeAt = null;
    this.pendingDecision = null;
    this.history = new Map();
    this.latest = null;
    this.lastExecution = null;
    this.gimbalSource = null;
    this.pending = null;
    this.inflight = false;
    this.fetchStartedAt = null;
    this.decision = null;
    this.execution = null;
    this.decisionTime = -Infinity;
    this.decisionFrameId = null;
    this.lastFrame = -1;
    this.epoch = null;
    this.nextFrameAt = 0;
    this.startedAt = this.clock();
    this.lastDriveTick = null;
    this.lastPositionAt = this.lastCountedDecision = this.timing = this.timingStart = null;
    this.targetState = this.visual ? 'searching' : 'uwb';
    this.sceneTrail = [];
    this.sceneKey = null;
    this.board.reset();
  }
  // Keep one small aggregate per second in the ordinary service log, even
  // when the experiment recorder is full. Timestamps never renew a command.
  recordControl(now) {
    const e = this.execution;
    const bucket = this.timing ??= { since: this.timingStart ?? now, ticks: 0, positions: 0, decisions: 0,
      maxAge: 0, maxStep: 0, maxPositionAge: 0, peak: 0, gates: {} };
    bucket.ticks++;
    bucket.maxSupervisorGap = Math.max(bucket.maxSupervisorGap ?? 0, this.tickGap ?? 0);
    if (e.measurementAt != null && e.measurementAt !== this.lastPositionAt) {
      this.lastPositionAt = e.measurementAt;
      bucket.positions++;
    }
    if (this.decisionTime !== this.lastCountedDecision) {
      this.lastCountedDecision = this.decisionTime;
      bucket.decisions++;
    }
    bucket.maxAge = Math.max(bucket.maxAge, now - this.decisionTime);
    bucket.maxStep = Math.max(bucket.maxStep, e.drive?.timing?.controlDtMs ?? 0);
    bucket.maxPositionAge = Math.max(bucket.maxPositionAge, e.drive?.timing?.measurementAgeMs ?? 0);
    bucket.peak = Math.max(bucket.peak, e.throttlePercent ?? 0);
    const gate = e.reverseBlocked ? 'reverse_blocked' : e.drive?.gate || 'unknown';
    const key = this.decision.mode + '/' + gate;
    bucket.gates[key] = (bucket.gates[key] || 0) + 1;
    if (now - bucket.since >= 1000) this.flushTiming(now);
  }
  flushTiming(now) {
    const b = this.timing;
    if (!b) return;
    this.timing = null;
    this.timingStart = now;
    const lastFrame = this.history.get(this.lastFrame);
    const age = at => Number.isFinite(at) ? Math.round(now - at) : '-';
    const gates = Object.entries(b.gates).map(([k,v]) => k + '=' + v).join(',');
    const reason = [
      'ms=' + age(b.since), 'source=' + (this.visual ? 'stereo' : 'uwb'),
      'ticks=' + b.ticks, 'positions=' + b.positions, 'decisions=' + b.decisions,
      'maxStepMs=' + b.maxStep, 'maxPosAgeMs=' + b.maxPositionAge,
      'maxDecisionAgeMs=' + Math.round(b.maxAge), 'decisionAgeMs=' + age(this.decisionTime),
      'imageAgeMs=' + age(lastFrame?.timeMs), 'pending=' + Number(!!this.pending),
      'fetching=' + Number(this.inflight), 'peakThrottle=' + b.peak.toFixed(1), gates
    ].join(' ');
    const pending = this.pending;
    const reportStart = this.clock();
    this.board.event('timing', {reason, pipeline:{
      previous_timing_cost_ms:this.lastTimingCostMs,
      max_supervisor_gap_ms:Math.round(b.maxSupervisorGap ?? 0),
      at_ms:now,
      decision_frame:this.decisionFrameId,
      observation_age_ms:Number.isFinite(this.decisionTime) ? Math.round(now-this.decisionTime) : null,
      pending_frame:pending?.id ?? null,
      pending_ms:pending ? Math.round(now-pending.sentAt) : null,
      fetch_ms:this.inflight ? Math.round(now-this.fetchStartedAt) : null,
      queued_decision_frame:this.pendingDecision?.id ?? null
    }});
    this.lastTimingCostMs = Math.round(this.clock()-reportStart);
  }
  stop(reason = null, source = reason ? 'supervisor' : 'session_stop', runtime = null) {
    if (!this.active) return;
    const from_phase = this.phase;
    const stoppedAt = this.clock();
    const lastDriveAge = this.lastDriveTick === null ? null : Math.round(stoppedAt-this.lastDriveTick);
    ++this.generation;
    this.phase = reason ? 'fault' : 'idle';
    this.lastReason = reason;
    clearInterval(this.timer);
    this.ready = false;
    const policy = this.policy;
    this.policy = null;
    if (policy?.closed) {
      this.retiring = policy.closed;
      policy.closed.then(() => {
        if (this.retiring === policy.closed) this.retiring = null;
      });
    }
    try {
      this.board.neutral(reason || 'cinema_stop');
    } finally {
      policy?.close();
    }
    if (this.acquiredCamera) this.board.releaseCamera();
    this.board.releasePerception?.();
    this.acquiredCamera = false;
    this.cameraReady = false;
    // Snapshot the triggering time, not the end of camera teardown.
    this.flushTiming(stoppedAt);
    this.clearObservation();
    this.targetState = 'idle';
    this.board.event('stop', {reason: reason || source, source, from_phase,
      fault: this.phase === 'fault', ...(runtime ? {runtime} : {}),
      ...(source === 'drive_lease' ? {drive_gap_ms:lastDriveAge, lease_ms:this.board.leaseMs,
        last_timing_cost_ms:this.lastTimingCostMs} : {})});
  }
  setVision(enabled, target = this.visionTarget) {
    if (this.phase === 'paused') throw new Error('请先停止或继续运镜');
    if (this.phase === 'starting') throw new Error('运镜正在启动');
    if (!['swimmer', 'swim_cap', 'vessel'].includes(target)) throw new Error('未知的视觉目标');
    const capability = this.visionTargets()[target];
    if (this.active && this.visual === enabled && this.visionTarget === target) return;
    const wasActive = this.active;
    if (wasActive) this.stop(null, 'vision_change');
    this.visual = enabled;
    this.visionTarget = target;
    this.lastReason = enabled && !capability.available ? capability.reason : null;
    // An unavailable target remains selected, with motion stopped until its
    // model is installed. Selecting a class is not evidence of runtime readiness.
    if (wasActive && (!enabled || capability.available)) this.start();
    this.board.event('vision', {visual:enabled, vision_target:target});
  }
  vision(result) {
    if (!this.active || this.phase === 'paused' || !this.visual || result?.detector !== this.visionTarget
        || !result.frame_id || !['detected','predicted','no_target'].includes(result.state)) return;
    const target = selectedSwimmer(result);
    this.latest = {id:result.frame_id, target, state:target?'detected':result.state==='predicted'?'coasting':'searching'};
  }
  async pollFrame(generation) {
    if (!this.active || this.phase === 'paused' || this.recovery?.stage === 'waiting' || this.waitingReason || !this.ready || this.inflight || this.pending) return;
    const history = this.history;
    const selection = this.visual ? this.latest : null;
    if (this.visual && !selection) return;
    this.inflight = true;
    const fetchStartedAt = this.fetchStartedAt = this.clock();
    try {
      const frame = await this.board.frame(selection?.id);
      if (generation !== this.generation || history !== this.history || !frame) return;
      const now = this.clock();
      if (this.epoch && frame.epoch !== this.epoch) throw new Error('画面已重新连接，请重新启动运镜');
      if (frame.sequence <= this.lastFrame || now - frame.timeMs > DECISION_MAX_AGE_MS
        || frame.timeMs > now || (selection && selection.id !== frame.id)) return;
      // A cached JPEG (or visual detection) from the pause cannot restart propulsion.
      const resuming = this.resumeAt !== null;
      if (resuming && frame.timeMs < this.resumeAt) return;
      this.resumeAt = null;
      this.epoch = frame.epoch;
      this.lastFrame = frame.sequence;
      this.pending = {id:frame.id, timeMs:frame.timeMs, sequence:frame.sequence,
        fetchStartedAt, sentAt:now, targetState:selection?.state || 'uwb'};
      this.history.set(frame.sequence, this.pending);
      if (this.history.size > 8) this.history.delete(this.history.keys().next().value);
      this.policy.send({type:'frame',frameId:frame.sequence,timeMs:frame.timeMs,jpeg:frame.jpeg,
        visualEnabled:this.visual,target:selection?.target || null, ...(resuming ? {resetWindow:true} : {})});
    } catch (error) {
      if (generation !== this.generation || history !== this.history) return;
      if (error.name === 'TimeoutError') this.pause('相机取帧超时', 'camera_timeout');
      else this.stop(error.message, 'camera');
    } finally {
      if (generation === this.generation && history === this.history) this.inflight = false;
    }
  }
  receive(sample, generation) {
    const flushed = sample.flushed === true;
    const request = flushed ? this.pendingDecision : this.pending;
    if (generation !== this.generation || !request || sample.frameId !== request.sequence || sample.timeMs !== request.timeMs) return;
    if (sample.type === 'observation_gap')
      return this.pause('相机采样不连续，请检查画面', 'observation_gap', sample.reason);
    if (flushed) this.pendingDecision = null;
    else this.pending = null;
    const receivedAt = this.clock();
    if (receivedAt - request.timeMs > DECISION_MAX_AGE_MS)
      return this.pause('策略或画面超时', 'worker_timeout');
    if (!flushed) {
      request.prepared = sample.pipeline;
      request.receivedAt = receivedAt;
    }
    this.targetState = request.targetState;
    if (!flushed) {
      // The worker may release this batch while the next JPEG is in flight.
      this.pendingDecision = Number.isFinite(sample.nextDecisionMs) && sample.nextDecisionMs > request.timeMs
        ? request : null;
    }
    if (!sample.decision) return;
    const observation = this.history.get(sample.decision.observationFrameId);
    if (!observation || observation.timeMs !== sample.decision.observationTimeMs ||
        observation.timeMs <= this.decisionTime || observation.timeMs > request.timeMs ||
        this.clock() - observation.timeMs > DECISION_MAX_AGE_MS) return;
    this.decision = sample.decision;
    this.decisionFrameId = observation.id;
    this.decisionTime = observation.timeMs;
    if (!this.recovery) this.phase = 'running';
    this.hasRun = true;
    const prep = observation.prepared, work = sample.pipeline;
    const elapsed = (a, b) => Number.isFinite(a) && Number.isFinite(b) && a >= b ? Math.round(a-b) : null;
    const duration = value => elapsed(value, 0);
    this.board.event('decision', {frame_id:observation.id,decision:sample.decision,visual:this.visual,
      target:observation.targetState,version:this.version, pipeline:{
        release:work?.release ?? null, request_frame:request.id,
        observation_age_ms:elapsed(receivedAt, observation.timeMs),
        fetch_ms:elapsed(observation.sentAt, observation.fetchStartedAt),
        capture_to_send_ms:elapsed(observation.sentAt, observation.timeMs),
        worker_read_delay_ms:elapsed(prep?.readMs, observation.sentAt),
        prepare_ms:duration(prep?.prepareMs), actor_ms:duration(work?.actorMs),
        due_ms:work?.dueMs ?? null, samples:work?.samples ?? null,
        observation_to_slot_ms:elapsed(work?.dueMs, observation.timeMs),
        scheduling_delay_ms:elapsed(work?.actorStartMs, work?.dueMs),
        serialization_ms:elapsed(work?.readyMs, work?.actorEndMs),
        result_delivery_ms:elapsed(receivedAt, work?.readyMs)
      }});
  }
  // Invalidate pending JPEGs and delayed actor replies without changing the
  // worker, the camera epoch, the monotonic sequence or the radio tag binding.
  invalidateMotion(now) {
    this.board.pauseDrive?.();
    this.flushTiming(now);
    this.timingStart = null;
    this.history = new Map();
    this.inflight = false;
    this.pending = this.latest = this.execution = this.lastExecution = this.decision = null;
    this.decisionTime = -Infinity;
    this.decisionFrameId = this.pendingDecision = this.gimbalSource = this.lastDriveTick = null;
    this.targetState = 'searching';
  }
  driveExpired(at) {
    if (this.lastDriveTick === null || !(at-this.lastDriveTick > this.board.leaseMs)) return false;
    this.stop('船体控制指令续期超时', 'drive_lease');
    return true;
  }
  // Called synchronously at the bridge socket, after mixing and preview
  // logging. A slow computation cannot borrow a new command timestamp.
  checkRecoveryOutput() {
    const r = this.recovery;
    if (!r) return;
    const blocked = this.board.blocker(true) || this.board.acquiring?.();
    const sample = this.board.recoveryFeedback();
    const now = this.clock();
    if (blocked || !this.board.ownerConnected() || r.stage !== 'verifying' ||
        !this.decision || !sample || sample.link !== r.previous.link ||
        sample.sequence !== r.previous.sequence || now-r.previous.at > (this.board.gimbalMaxAgeMs ?? 300) ||
        now >= r.until || now-this.lastSupervisorAt > this.board.leaseMs ||
        now-this.decisionTime > DECISION_MAX_AGE_MS || this.lastDriveTick === null)
      throw new Error(blocked || '自动恢复发送条件已失效');
    r.outputAt = now;
  }
  recoveryState() {
    const now = this.clock(), r = this.recovery, last = this.lastRecovery;
    return {
      recovery: r ? { active:true, source:r.source, reason:r.reason, stage:r.stage,
        elapsed_ms:Math.round(now-r.since), remaining_ms:Math.max(0, Math.ceil(r.until-now)) } : null,
      last_recovery: last && now-last.at < 8000 ? { source:last.source, reason:last.reason,
        outcome:last.outcome, duration_ms:last.duration_ms, age_ms:Math.round(now-last.at) } : null
    };
  }
  finishRecovery(outcome, now) {
    const r = this.recovery;
    if (!r) return;
    this.recovery = null;
    this.lastRecovery = {source:r.source, reason:r.reason, outcome, duration_ms:Math.round(now-r.since), at:now};
    this.board.event('recovery_end', {...this.lastRecovery, retries:r.retries});
  }
  recheckRecovery(now, feedback) {
    const r = this.recovery;
    this.invalidateMotion(now);
    this.resumeAt = null;
    r.stage = 'waiting';
    r.after = now;
    r.previous = feedback;
    r.count = 0;
    r.retries = (r.retries ?? -1) + 1;
  }
  // The 50 ms supervisor owns recovery. No delayed callback, client timer or
  // second fault can restart or extend this interval.
  checkRecovery(now, attitudeGap) {
    const r = this.recovery;
    if (this.tickGap > this.board.leaseMs || !this.board.ownerConnected()) {
      this.stop('运镜控制连接或调度中断', 'recovery_control_lost');
      return false;
    }
    if (now >= r.until) {
      this.manualPause(r.reason, r.source, 'recovery_expired');
      return false;
    }
    const sample = this.board.recoveryFeedback();
    const previous = r.previous;
    if (!sample || !sample.link || sample.link !== previous.link ||
        !Number.isInteger(sample.sequence) || sample.sequence < 0 || sample.sequence > 65535 ||
        !Number.isFinite(sample.at) || sample.at < previous.at || sample.at > this.clock()) {
      this.stop('云台反馈来源或时钟变化', 'recovery_feedback');
      return false;
    }
    const advance = (sample.sequence - previous.sequence) & 0xffff;
    if (advance >= 0x8000) {
      this.stop('云台反馈序号回退', 'recovery_feedback');
      return false;
    }
    const acquiring = this.board.acquiring?.();
    if (acquiring || !this.ready || !this.cameraReady) {
      this.manualPause(acquiring || '相机或策略未就绪', r.source, 'recovery_blocked');
      return false;
    }
    const maxAge = this.board.gimbalMaxAgeMs ?? 300;
    if (attitudeGap || now-sample.at > maxAge ||
        (!advance && now-previous.at > maxAge)) {
      if (r.stage === 'verifying' || r.count) this.recheckRecovery(now, previous);
      return false;
    }
    if (advance && sample.at > r.after && sample.at > previous.at) {
      // A gap can fall entirely between ticks. Never count packets across it.
      if (r.count && sample.at-previous.at > maxAge) this.recheckRecovery(now, sample);
      r.previous = sample;
      r.count++;
    }
    if (r.count < 2) return false;
    if (r.stage === 'waiting') {
      r.stage = 'verifying';
      this.resumeAt = this.nextFrameAt = now;
      this.latest = null;
    }
    return true;
  }
  pause(reason, source, detail = null) {
    if (!this.active || this.phase === 'paused') return;
    const now = this.clock();
    if (this.driveExpired(now)) return;
    if (this.recovery) {
      if (now >= this.recovery.until || !TRANSIENT.has(source))
        return this.manualPause(reason, source, 'recovery_expired');
      return this.recheckRecovery(now, this.recovery.previous);
    }
    const feedback = this.board.recoveryFeedback?.();
    if (!TRANSIENT.has(source) || !this.hasRun || !this.ready || !this.cameraReady || this.waitingReason ||
        !this.board.ownerConnected?.() || !feedback?.link || !Number.isFinite(feedback.at) ||
        !Number.isInteger(feedback.sequence) || feedback.sequence < 0 || feedback.sequence > 65535)
      return this.manualPause(reason, source, detail);
    const observation_age_ms = Number.isFinite(this.decisionTime) ? Math.round(now-this.decisionTime) : null;
    this.phase = 'starting';
    this.startedAt = now;
    this.board.neutral(reason);
    this.recovery = {reason, source, since:now, until:now+RECOVERY_MS};
    this.recheckRecovery(now, feedback);
    this.board.event('recovery_start', {reason, source, detail, observation_age_ms, budget_ms:RECOVERY_MS});
  }
  manualPause(reason, source, detail = null) {
    if (!this.active || this.phase === 'paused') return;
    const now = this.clock();
    // Even if a timer or HTTP callback runs before the next supervisor tick,
    // it may not downgrade a missed hull lease to a recoverable frame gap.
    if (this.driveExpired(now)) return;
    const from_phase = this.phase;
    const age = Number.isFinite(this.decisionTime) ? Math.round(now-this.decisionTime) : null;
    this.phase = 'paused';
    this.pauseId = randomUUID();
    this.lastReason = reason;
    this.waitingReason = null;
    this.board.neutral(reason);
    this.invalidateMotion(now);
    this.finishRecovery('manual', now);
    this.board.event('pause', {reason, source, detail, from_phase, observation_age_ms:age, pause_id:this.pauseId});
  }
  resume(id) {
    if (this.phase !== 'paused' || !id || id !== this.pauseId) throw new Error('暂停已变更');
    const blocker = this.resumeBlocker();
    if (blocker) throw new Error(blocker);
    this.board.neutral('cinema_resume');
    this.resumeAt = this.startedAt = this.nextFrameAt = this.clock();
    this.pauseId = this.lastReason = null;
    this.phase = 'starting';
    this.board.event('resume', {source:'operator', pause_id:id});
  }
  waitForTarget(reason, now) {
    if (!this.waitingReason) {
      if (this.phase === 'running' || this.lastDriveTick !== null) this.board.neutral(reason);
      this.invalidateMotion(now);
      this.phase = 'starting';
      this.board.event('waiting_target', { reason });
    }
    this.waitingReason = reason;
    if (this.ready && this.cameraReady) this.startedAt = now;
  }
  tick() {
    if (!this.active) return;
    try {
      const now = this.clock();
      this.tickGap = this.lastSupervisorAt === null ? 0 : now-this.lastSupervisorAt;
      this.lastSupervisorAt = now;
      if (this.driveExpired(now)) return;
      const blocker = this.board.blocker(true);
      const attitudeGap = !!blocker && this.board.isAttitudeGap?.(blocker);
      if (blocker && !attitudeGap) return this.stop(blocker);
      if (this.phase === 'paused') return;
      if (this.recovery && !this.checkRecovery(now, attitudeGap)) return;
      if (this.phase === 'starting' && now - this.startedAt > STARTUP_MS)
        return this.stop(this.retiring ? '上一个策略进程尚未退出' : '策略或带时间戳的相机画面未就绪', 'startup_timeout');
      if (attitudeGap) {
        if (this.hasRun) return this.pause(blocker, 'gimbal_age');
        // Still cold and neutral. No old frame can initiate propulsion after the gap.
        if (!this.waitingReason) {
          this.board.neutral(blocker);
          this.invalidateMotion(now);
          this.board.event('waiting_attitude', {reason:blocker});
        }
        this.waitingReason = blocker;
        return;
      }
      if (this.awaitingWorker) {
        if (this.retiring) return;
        this.awaitingWorker = false;
        this.openResources();
        return;
      }
      if (this.cameraReady === false) {
        this.cameraReady = this.board.camera(this.visual, this.visionTarget) !== false;
        if (!this.cameraReady) return;
      }
      const acquiring = this.recovery ? null : this.board.acquiring?.();
      if (acquiring) {
        if (missingPosition(acquiring)) return this.waitForTarget(acquiring, now);
        if (this.phase === 'running') return this.stop(acquiring);
        return;
      }
      if (this.waitingReason) {
        this.resumeAt = now;
        this.nextFrameAt = now;
        this.waitingReason = null;
      }
      if (this.phase === 'running' && now - this.decisionTime > DECISION_MAX_AGE_MS)
        return this.pause('策略或画面超时', 'decision_age');
      if (this.ready && !this.pending && !this.inflight && now >= this.nextFrameAt) {
        // Anchor the next request to the 5 Hz sampling clock rather than the
        // completion time of a delayed tick. Skip missed slots, never burst.
        const due = this.nextFrameAt || now;
        this.nextFrameAt = due + (Math.floor((now-due)/FRAME_PERIOD_MS)+1)*FRAME_PERIOD_MS;
        if (this.nextFrameAt-now < FRAME_PERIOD_MS/2) this.nextFrameAt += FRAME_PERIOD_MS;
        void this.pollFrame(this.generation);
      }
      if (this.decision) {
        const driveAt = this.clock();
        if (this.driveExpired(driveAt)) return;
        if (driveAt-this.decisionTime > DECISION_MAX_AGE_MS)
          return this.pause('策略或画面超时', 'decision_age');
        if (this.recovery && (driveAt >= this.recovery.until || driveAt-now > this.board.leaseMs))
          return this.manualPause(this.recovery.reason,this.recovery.source,'recovery_expired');
        this.lastDriveTick = driveAt;
        this.execution = this.board.execute(this.decision, driveAt - this.decisionTime);
        if (this.recovery) {
          if (!this.execution.safe) return this.stop(this.execution.reason || '执行未获准');
          this.phase = 'running';
          this.finishRecovery('recovered', this.recovery.outputAt ?? driveAt);
        }
        if (!this.execution.safe && this.board.acquiring && missingPosition(this.execution.reason))
          return this.waitForTarget(this.execution.reason, now);
        if (!this.execution.safe) return this.stop(this.execution.reason);
        this.recordControl(driveAt);
        if (this.driveExpired(this.clock())) return;
        this.rememberScene(this.execution.scene);
        const a = this.execution.coordination;
        // Also record a change of execution inside a single 500 ms policy slot.
        const adjustment = a && [a.executionIntentId, a.rangeRecovery, a.rangePreview, a.headroomSide,
          a.goalAdjustment, a.planner, a.feedbackAt != null].join('/');
        if (this.lastExecution?.adjustment !== adjustment ||
          this.lastExecution?.frame !== this.decisionFrameId || this.lastExecution?.reason !== this.execution.reason
          || this.lastExecution?.gate !== this.execution.drive?.gate || this.lastExecution?.arc !== this.execution.drive?.arcActive) {
          this.lastExecution = {frame:this.decisionFrameId,reason:this.execution.reason,adjustment,
            gate:this.execution.drive?.gate,arc:this.execution.drive?.arcActive};
          this.board.event('execution', {frame_id:this.decisionFrameId, intent_id:this.decision.intentId,
            requested_mode:this.decision.mode, executed_mode:this.execution.executedMode,
            executed_intent:this.execution.executedIntent, coordination:a,
            reason:this.execution.reason, position_source:this.visual ? 'stereo' : 'uwb',
            target_distance_m:this.execution.distanceM, uwb_distance_m:this.visual ? null : this.execution.distanceM,
            reference_offset_ne:this.execution.referenceOffsetNE, actual_offset_ne:this.execution.actualOffsetNE,
            reference_velocity_ne_mps:this.execution.referenceVelocityNE, measured_velocity_ne_mps:this.execution.measuredVelocityNE,
            heading_error_deg:this.execution.headingErrorDeg, drive:this.execution.drive,
            pwm_semantics:'local_mixer_preview',
            left_pwm:this.execution.leftPwm, right_pwm:this.execution.rightPwm, reverse_blocked:this.execution.reverseBlocked,
            throttle_percent:this.execution.throttlePercent, steering_deg:this.execution.steeringDegrees});
        }
      }
    } catch (error) { this.stop(error.message); }
  }
}
