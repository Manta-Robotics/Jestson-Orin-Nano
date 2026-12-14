import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';
import { CinematographyExecutor } from '../backend/cinematography_executor.js';
import { CinematographySession } from '../backend/cinematography_session.js';

const source = fs.readFileSync(new URL('../backend/server.js', import.meta.url), 'utf8');
function serverFunction(name, context) {
  const tail = source.slice(source.indexOf(`function ${name}(`));
  return vm.runInNewContext('(' + tail.slice(0, tail.indexOf('\n}') + 2) + ')', context);
}
function outputFixture(center = 1500) {
  const commands = [], events = [];
  const context = { PWM_CENTER: center, PWM_MAX: 2000, PWM_MIN: 1000,
    ROVER_THROTTLE_MIN: -100, ROVER_THROTTLE_MAX: 100,
    ROVER_STEERING_MIN: -45, ROVER_STEERING_MAX: 45,
    ROVER_MANUAL_THROTTLE_LIMIT: 100, ROVER_MANUAL_STEERING_LIMIT: 45,
    ROVER_CONTROL_PROTOCOL: 'manual_control', ROVER_LEFT_CHANNEL: 1, ROVER_RIGHT_CHANNEL: 2,
    systemState: { motorStatus: {} },
    asFiniteNumber: (v, fallback) => Number.isFinite(Number(v)) ? Number(v) : fallback,
    clamp: (v, lo, hi) => Math.max(lo, Math.min(hi, v)),
    toPwm: v => Math.round(Math.max(1000, Math.min(2000, v))),
    sendMavlinkCommand: (command, params) => commands.push({ command, ...params }),
    emitDashboardState: (name, state) => events.push({ name, ...state }) };
  context.normalizeRoverControl = serverFunction('normalizeRoverControl', context);
  return { context, commands, events, send: serverFunction('sendManualRoverOutput', context) };
}

test('cinema reverse or either pivot direction returns both configured neutral PWMs and zero downlink axes', () => {
  for (const center of [1500, 1520]) {
    const f = outputFixture(center);
    for (const request of [{ throttle: -20, steering: 0 }, { throttle: 0, steering: 10 },
      { throttle: 0, steering: -10 }, { throttle: 5, steering: 15 },
      { throttle: 0, steering: .04 }, { throttle: 0, steering: -.04 }]) {
      const result = f.send(request, 'PPO');
      assert.equal(result.reverseBlocked, true);
      assert.equal(result.leftPwm, center); assert.equal(result.rightPwm, center);
      assert.equal(f.commands.at(-1).throttle, 0); assert.equal(f.commands.at(-1).steering, 0);
      assert.equal(f.commands.at(-1).command, 'ROVER_DRIVE');
      assert.equal(f.commands.at(-1).motorTargetSemantics, true);
      assert.equal(f.context.systemState.roverControl.leftPwm, center);
      assert.equal(f.events.at(-1).rightPwm, center);
    }
  }
});

test('forward same-direction requests pass through, recover after a blocked request, and other owners keep their original behavior', () => {
  const f = outputFixture();
  f.send({ throttle: -10, steering: 0 }, 'PPO');
  for (const request of [{ throttle: 40, steering: 5 }, { throttle: 40, steering: -5 }, { throttle: 20, steering: 9 }, { throttle: 0, steering: 0 }]) {
    const expected = f.context.normalizeRoverControl(request), applied = f.send(request, 'PPO');
    assert.equal(applied.reverseBlocked, undefined);
    for (const key of ['throttle', 'steering', 'leftPwm', 'rightPwm']) assert.equal(applied[key], expected[key]);
    assert.ok(applied.leftPwm >= 1500 && applied.rightPwm >= 1500);
  }
  for (const owner of ['WEB', 'UWB_IMU_RELATIVE', 'UWB_TRADITIONAL', 'UWB_NEURAL']) {
    const applied = f.send({ throttle: -10, steering: 2 }, owner);
    assert.equal(applied.throttle, -10); assert.equal(applied.steering, 2);
    assert.equal(applied.reverseBlocked, undefined);
  }
});

function cinemaOutput(executor, f, telemetry = () => ({}), clock = Date.now) {
  const start = source.indexOf('  execute(decision, ageMs) {');
  const end = source.indexOf('\n  }\n});\nfunction cinemaBlocker', start) + 4;
  return vm.runInNewContext('(' + source.slice(start, end).trim().replace(/^execute/, 'function') + ')', {
    cinemaExecutor: executor, cinemaControlTelemetry: telemetry, Date: { now: clock }, systemState: { isConnected: true },
    gimbalState: { feedback: {} }, buildCinematographyScene: () => null, sendManualRoverOutput: f.send, lastRoverCommandAt: 0 });
}

test('cinema execution reports applied neutral motion and clears output accumulation while retaining the visual session', () => {
  const f = outputFixture();
  const requested = { safe: true, reason: 'gimbal_headroom', throttlePercent: 0, steeringDegrees: 12,
    forwardSpeedMps: 0, yawRateDegS: 5, executedMode: 'move', gimbalYawResidualDegS: 1, gimbalPitchResidualDegS: 1 };
  const executor = new CinematographyExecutor();
  executor.step = () => ({ ...requested });
  executor.drive.cruise = 10;
  executor.drive.propulsion.limiter.motors = { left: 12, right: 8 };
  executor.reference = { north: 1, east: 2 };
  const execute = cinemaOutput(executor, f);
  const applied = execute({}, 0);
  assert.equal(applied.safe, true); assert.equal(applied.reverseBlocked, true);
  assert.equal(applied.executedMode, 'stop'); assert.equal(applied.reason, 'reverse_blocked');
  for (const key of ['throttlePercent', 'steeringDegrees', 'forwardSpeedMps', 'yawRateDegS']) assert.equal(applied[key], 0);
  assert.equal(executor.drive.cruise, 0); assert.equal(executor.reference, null);
  assert.deepEqual(executor.drive.propulsion.limiter.motors, { left: 0, right: 0 });
  assert.equal(f.commands.length, 1);
  const session = new CinematographySession({ blocker: () => null });
  session.phase = 'running'; session.execution = applied;
  assert.equal(session.state().executed_mode, 'STOP');
  assert.match(session.state().reason, /倒退请求已拦截/);
  assert.equal(session.state().can_stop, true);
});

test('actual PPO executor passes both forward arcs through one protected output and world hold sends neutral', () => {
  for (const sign of [-1, 1]) {
    const f = outputFixture();
    const executor = new CinematographyExecutor({ max_speed_mps: 2, commissioning_speed_mps: 2,
      relative_throttle_limit_percent: 90, relative_throttle_accel_percent_s: 30,
      steering_slew_deg_s: 9, bearing_sign: 1, bearing_scale: 1, bearing_offset_deg: 0 });
    let now = 10000;
    const telemetry = () => ({
      armed: true, flightMode: 'MANUAL', pilotSteering: { ready: true, type: 0 },
      uwb: { online: true, fresh: true, measurementStatus: 'trusted', measurementUpdatedAt: now,
        distanceM: 5, azimuthDeg: 0, sensors: [] },
      attitude: { yaw: 0, yawRateDegS: 0, updatedAt: now }
    });
    const execute = cinemaOutput(executor, f, telemetry, () => now);
    const d = { mode: 'move', intentId: 1, event: 'continue', radialMps: 0, tangentialMps: sign * 0.8,
      yawDps: 0, pitchDps: 0 };
    const session = new CinematographySession({ blocker: () => null });
    session.phase = 'running';
    for (let i = 0; i < 15; i++, now += 100) {
      const result = session.execution = execute(d, 10);
      assert.equal(result.safe, true); assert.equal(result.reverseBlocked, false);
      assert.equal(f.commands.length, i + 1);
      assert.equal(f.commands.at(-1).reason, 'cinematography');
      assert.ok(result.leftPwm >= 1500 && result.rightPwm >= 1500);
      if (i > 0) {
        assert.ok((result.leftPwm - result.rightPwm) * sign > 0);
        assert.equal(session.state().arc_active, true);
        assert.equal(session.state().drive_gate, 'tracking');
      }
    }
    const stopped = session.execution = execute({ ...d, intentId: 2, mode: 'world_hold', tangentialMps: 0 }, 10);
    assert.equal(f.commands.length, 16);
    assert.equal(stopped.leftPwm, 1500); assert.equal(stopped.rightPwm, 1500);
    assert.equal(session.state().arc_active, false);
  }
});
