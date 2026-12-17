// One owner for the policy, its swimmer tracker and both hardware outputs.
import { missingPosition } from './follow_acquisition.js';
import { unavailableCinemaScene } from './cinematography_scene.js';

const monoMs = () => Number(process.hrtime.bigint()) / 1e6;
const DECISION_MAX_AGE_MS = 1000;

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
  get active() { return this.phase === 'starting' || this.phase === 'running'; }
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
    const model = this.visionTargets()[this.visionTarget];
    const blocker = this.active ? null : this.board.blocker() || (this.visual && !model.available ? model.reason : null);
    return {available:true, state:this.phase, mode:this.active?'ppo':null, modes:['ppo'],
      p_enabled:this.visual, vision_target:this.visionTarget, vision_targets:this.visionTargets(),
      perception_task:this.board.perceptionTask?.() ?? null,
      gimbal_model:this.board.gimbalModel?.(this.visionTarget) ?? null,
      position_source:this.visual ? 'stereo' : 'uwb', gimbal_tracking_source:this.visual ? 'mono' : 'uwb',
      scene:this.sceneState(), can_set_p:this.phase !== 'starting',
      target_state:this.targetState, intent_mode:this.decision?.mode.toUpperCase() ?? null,
      executed_mode:this.execution?.executedMode?.toUpperCase() ?? null,
      drive_gate:this.execution?.reverseBlocked ? 'reverse_blocked' : this.execution?.drive?.gate ?? null,
      arc_active:!this.execution?.reverseBlocked && this.execution?.drive?.arcActive === true,
      target_distance_m:this.execution?.distanceM ?? null,
      uwb_distance_m:this.visual ? null : this.execution?.distanceM ?? null, gimbal_source:this.active ? this.gimbalSource : null,
      policy_version:this.version || null, reason: this.lastReason || this.waitingReason || blocker ||
        (this.execution?.reason === 'holding_distance' ? 'holding_distance' : null) ||
        (this.execution?.reverseBlocked ? '倒退请求已拦截，推进器保持静止' : null),
      can_start:!this.active && !blocker, can_stop:this.active};
  }
  start() {
    const reason = this.board.blocker();
    if (this.active || reason) throw new Error(reason || '运镜已经启动');
    if (this.visual && !this.visionTargets()[this.visionTarget].available)
      throw new Error(this.visionTargets()[this.visionTarget].reason);
    this.phase = 'starting';
    this.lastReason = null;
    this.acquiredCamera = false;
    this.version = null;
    this.clearObservation();
    const generation = ++this.generation;
    try {
      this.board.neutral('cinema_start');
      this.board.prepare?.(this.visual, this.visionTarget);
      this.policy = this.board.openPolicy({
        ready: version => {
          if (generation !== this.generation) return;
          this.version = version;
          this.ready = true;
        },
        sample: sample => this.receive(sample, generation),
        error: message => { if (generation === this.generation) this.stop(message); }
      });
      this.acquiredCamera = true;
      this.cameraReady = this.board.camera(this.visual, this.visionTarget) !== false;
      this.timer = setInterval(() => this.tick(), 50);
      this.timer.unref?.();
      this.board.event('start', {visual:this.visual, vision_target:this.visionTarget});
    } catch (error) {
      this.stop(error.message);
      throw error;
    }
  }
  clearObservation() {
    this.waitingReason = null;
    this.resumeAt = null;
    this.due = this.pendingDecision = null;
    this.history = new Map();
    this.latest = null;
    this.lastExecution = null;
    this.gimbalSource = null;
    this.pending = null;
    this.inflight = false;
    this.decision = null;
    this.execution = null;
    this.decisionTime = -Infinity;
    this.decisionFrameId = null;
    this.lastFrame = -1;
    this.epoch = null;
    this.nextFrameAt = 0;
    this.startedAt = this.clock();
    this.lastDriveTick = null;
    this.targetState = this.visual ? 'searching' : 'uwb';
    this.sceneTrail = [];
    this.sceneKey = null;
    this.board.reset();
  }
  stop(reason = null) {
    if (!this.active) return;
    ++this.generation;
    this.phase = reason ? 'fault' : 'idle';
    this.lastReason = reason;
    clearInterval(this.timer);
    this.ready = false;
    this.policy?.close();
    this.policy = null;
    this.board.neutral(reason || 'cinema_stop');
    if (this.acquiredCamera) this.board.releaseCamera();
    this.board.releasePerception?.();
    this.acquiredCamera = false;
    this.cameraReady = false;
    this.clearObservation();
    this.targetState = 'idle';
    this.board.event('stop', {reason});
  }
  setVision(enabled, target = this.visionTarget) {
    if (this.phase === 'starting') throw new Error('运镜正在启动');
    if (!['swimmer', 'swim_cap', 'vessel'].includes(target)) throw new Error('未知的视觉目标');
    const capability = this.visionTargets()[target];
    if (this.active && this.visual === enabled && this.visionTarget === target) return;
    const wasActive = this.active;
    if (wasActive) this.stop();
    this.visual = enabled;
    this.visionTarget = target;
    this.lastReason = enabled && !capability.available ? capability.reason : null;
    // An unavailable target remains selected, with motion stopped until its
    // model is installed. Selecting a class is not evidence of runtime readiness.
    if (wasActive && (!enabled || capability.available)) this.start();
    this.board.event('vision', {visual:enabled, vision_target:target});
  }
  vision(result) {
    if (!this.active || !this.visual || result?.detector !== this.visionTarget
        || !result.frame_id || !['detected','predicted','no_target'].includes(result.state)) return;
    const target = selectedSwimmer(result);
    this.latest = {id:result.frame_id, target, state:target?'detected':result.state==='predicted'?'coasting':'searching'};
  }
  async pollFrame(generation) {
    const history = this.history;
    const selection = this.visual ? this.latest : null;
    if (this.visual && !selection) return;
    this.inflight = true;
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
      this.due = null;
      this.epoch = frame.epoch;
      this.lastFrame = frame.sequence;
      this.pending = {id:frame.id, timeMs:frame.timeMs, sequence:frame.sequence, targetState:selection?.state || 'uwb'};
      this.history.set(frame.sequence, this.pending);
      if (this.history.size > 8) this.history.delete(this.history.keys().next().value);
      this.policy.send({type:'frame',frameId:frame.sequence,timeMs:frame.timeMs,jpeg:frame.jpeg,
        visualEnabled:this.visual,target:selection?.target || null, ...(resuming ? {resetWindow:true} : {})});
    } catch (error) {
      if (generation === this.generation && history === this.history) this.stop(error.message);
    } finally {
      if (generation === this.generation && history === this.history) this.inflight = false;
    }
  }
  receive(sample, generation) {
    const flushed = sample.flushed === true;
    const request = flushed ? this.pendingDecision : this.pending;
    if (generation !== this.generation || !request || sample.frameId !== request.sequence || sample.timeMs !== request.timeMs) return;
    if (flushed) this.pendingDecision = null;
    else this.pending = null;
    if (this.clock() - request.timeMs > DECISION_MAX_AGE_MS) return;
    this.targetState = request.targetState;
    if (!flushed) {
      // Only the worker knows whether the observation batch is nonempty.
      this.due = Number.isFinite(sample.nextDecisionMs) && sample.nextDecisionMs > request.timeMs
        ? { request, at: sample.nextDecisionMs } : null;
    }
    if (!sample.decision) return;
    const observation = this.history.get(sample.decision.observationFrameId);
    if (!observation || observation.timeMs !== sample.decision.observationTimeMs ||
        observation.timeMs <= this.decisionTime || observation.timeMs > request.timeMs ||
        this.clock() - observation.timeMs > DECISION_MAX_AGE_MS) return;
    this.decision = sample.decision;
    this.decisionFrameId = observation.id;
    this.decisionTime = observation.timeMs;
    this.phase = 'running';
    this.board.event('decision', {frame_id:observation.id,decision:sample.decision,visual:this.visual,target:observation.targetState,version:this.version});
  }
  waitForTarget(reason, now) {
    if (!this.waitingReason) {
      if (this.phase === 'running' || this.lastDriveTick !== null) this.board.neutral(reason);
      this.board.pauseDrive?.();
      // Retire every pending frame and policy response, without releasing the
      // camera, detector or operator request. Keep the prior UWB tag binding.
      this.history = new Map();
      this.inflight = false;
      this.pending = this.latest = this.execution = this.lastExecution = this.decision = null;
      this.decisionTime = -Infinity;
      this.decisionFrameId = null;
      this.due = this.pendingDecision = null;
      this.lastDriveTick = null;
      this.phase = 'starting';
      this.targetState = 'searching';
      this.board.event('waiting_target', { reason });
    }
    this.waitingReason = reason;
    if (this.ready && this.cameraReady) this.startedAt = now;
  }
  tick() {
    if (!this.active) return;
    try {
      const now = this.clock();
      const blocker = this.board.blocker(true);
      if (blocker) return this.stop(blocker);
      if (this.phase === 'starting' && now - this.startedAt > 45000) return this.stop('策略或带时间戳的相机画面未就绪');
      if (this.cameraReady === false) {
        this.cameraReady = this.board.camera(this.visual, this.visionTarget) !== false;
        if (!this.cameraReady) return;
      }
      const acquiring = this.board.acquiring?.();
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
      if (this.phase === 'running' && now - this.decisionTime > DECISION_MAX_AGE_MS) return this.stop('策略或画面超时');
      if (this.ready && !this.pending && !this.inflight) {
        // The worker consumes stdin in order. A due decision need not stall
        // the next 5 Hz camera poll while its reply is in transit.
        if (this.due && !this.pendingDecision && now >= this.due.at && now - this.due.request.timeMs <= 600) {
          const { request } = this.due;
          this.due = null;
          this.pendingDecision = request;
          this.policy.send({ type: 'decide', frameId: request.sequence, timeMs: request.timeMs, throughMs: now });
        }
        if (now >= this.nextFrameAt) {
          this.nextFrameAt = now + 190;
          void this.pollFrame(this.generation);
        }
      }
      if (this.decision) {
        if (this.lastDriveTick !== null && now-this.lastDriveTick > this.board.leaseMs)
          return this.stop('船体控制指令续期超时');
        this.lastDriveTick = now;
        this.execution = this.board.execute(this.decision, now - this.decisionTime);
        if (!this.execution.safe && this.board.acquiring && missingPosition(this.execution.reason))
          return this.waitForTarget(this.execution.reason, now);
        if (!this.execution.safe) return this.stop(this.execution.reason);
        this.rememberScene(this.execution.scene);
        if (this.lastExecution?.frame !== this.decisionFrameId || this.lastExecution?.reason !== this.execution.reason
          || this.lastExecution?.gate !== this.execution.drive?.gate || this.lastExecution?.arc !== this.execution.drive?.arcActive) {
          this.lastExecution = {frame:this.decisionFrameId,reason:this.execution.reason,
            gate:this.execution.drive?.gate,arc:this.execution.drive?.arcActive};
          this.board.event('execution', {frame_id:this.decisionFrameId, intent_id:this.decision.intentId,
            requested_mode:this.decision.mode, executed_mode:this.execution.executedMode,
            reason:this.execution.reason, position_source:this.visual ? 'stereo' : 'uwb',
            target_distance_m:this.execution.distanceM, uwb_distance_m:this.visual ? null : this.execution.distanceM,
            reference_offset_ne:this.execution.referenceOffsetNE, actual_offset_ne:this.execution.actualOffsetNE,
            reference_velocity_ne_mps:this.execution.referenceVelocityNE, measured_velocity_ne_mps:this.execution.measuredVelocityNE,
            heading_error_deg:this.execution.headingErrorDeg, drive:this.execution.drive,
            left_pwm:this.execution.leftPwm, right_pwm:this.execution.rightPwm, reverse_blocked:this.execution.reverseBlocked,
            throttle_percent:this.execution.throttlePercent, steering_deg:this.execution.steeringDegrees});
        }
      }
    } catch (error) { this.stop(error.message); }
  }
}
