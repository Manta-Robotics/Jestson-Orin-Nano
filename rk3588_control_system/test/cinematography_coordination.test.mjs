import test from 'node:test';
import { readFileSync } from 'node:fs';
import vm from 'node:vm';
import { pwmFeedback } from '../backend/uwb_surge_model.js';
import { CinematographySession } from '../backend/cinematography_session.js';
import assert from 'node:assert/strict';
import { CinematographyExecutor } from '../backend/cinematography_executor.js';

const axis = { track_brake_accel_dps2: 560, track_max_accel_dps2: 260 };
const config = { jetson_uwb_only: true, rear_stabilization_enabled: true, arc_follow: { enabled: true },
  following_distance_m: 0.5, safety_distance_m: 0.3, bearing_sign: -1, bearing_deadband_deg: 6,
  uwb_timeout_ms: 450, navigation_timeout_ms: 700, commissioning_speed_mps: 2, max_speed_mps: 2 };
const create = (coordinationEnabled = true) => new CinematographyExecutor(config, {}, { coordinationEnabled, axis });
const world = Object.freeze({ mode: 'world_hold', event: 'reselect', intentId: 7,
  radialMps: 0, tangentialMps: 0, yawDps: 0, pitchDps: 0 });
const hold = Object.freeze({ ...world, mode: 'relative_hold' });
const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-8, a + ' != ' + b);
const neutral = r => assert.deepEqual([r.throttlePercent, r.steeringDegrees], [0, 0]);

function tick(c, i, decision, range, opt = {}) {
  const now = 10000 + i * 50, b = opt.bearing ?? 0;
  const uwb = { online: true, fresh: true, measurementStatus: 'trusted', directControl: true,
    measurementUpdatedAt: now - (opt.age ?? 0), distanceM: range, azimuthDeg: -b, followBearingDeg: b,
    rawDistanceM: opt.raw ?? range, rawDistanceUpdatedAt: now,
    sensors: opt.sensors ?? [{ receiverId: 1, tagId: opt.tag ?? 7, valid: true }] };
  const result = c.step({ now, connected: true, decision, decisionAt: now - (opt.decisionAge ?? 0),
    telemetry: { armed: true, flightMode: 'MANUAL', positionSource: opt.source ?? 'uwb', uwb,
      surgeFeedback: 'fb' in opt ? opt.fb : { at: now, duty: 0, steadyMps: 0 },
      pilotSteering: { ready: true, type: 0 }, attitude: { yaw: 0, yawRateDegS: 0, updatedAt: now } },
    gimbalFeedback: { yawDeg: opt.pan ?? b, pitchDeg: 0, updatedAt: now - (opt.panAge ?? 0),
      checksumValid: opt.checksum ?? true, attitudeValid: true } });
  assert.deepEqual([uwb.distanceM, uwb.followBearingDeg], [range, b]);
  return result;
}

test('world hold requires a measured excursion and resumes on the same policy ID', () => {
  const c = create();
  const out = [4.8, 5, 5.01, 5.1, 5.1, 4.9, 4.6, 4.4].map((d, i) => tick(c, i, world, d, { pan: 125 }));
  assert.ok(out.every(r => r.safe && r.originalMode === 'world_hold' && r.intentId === 7));
  assert.ok(out[1].coordination.upperRangeM > 5);
  for (const r of [out[0], out[1], out.at(-1)]) {
    neutral(r);
    assert.equal(r.executedIntent, 'world_hold');
    assert.equal(r.executedMode, 'stop');
  }
  for (const r of out.slice(2, 6)) {
    assert.ok(r.coordination.worldInterrupted);
    assert.equal(r.executedIntent, 'relative_hold');
  }
  assert.ok(out.some(r => r.drive.controller === 'rear' && r.throttlePercent > 0));
  assert.deepEqual([out[1], out[2], out[5], out.at(-1)].map(r => r.coordination.executionIntentId), [0, 1, 1, 2]);
});

test('UWB sight rate rejects apparent motion from delayed attitude during a constant turn', () => {
  for (const sign of [1, -1]) {
    const c = create();
    const rate = 10 * sign;
    for (let i = 0; i < 60; ++i) {
      const now = 10000 + i * 50;
      const age = (i % 3) * 50;
      const yaw = 0.05 * i * rate;
      const state = { distanceM: 3, measurementAt: now - 20,
        bearingDeg: 25 - (yaw - .02 * rate), acquisitionYawDeg: yaw - .02 * rate };
      const attitude = { yaw: yaw - rate * age / 1000, yawRateDegS: rate, updatedAt: now - age };
      c.coordinator.observe(now, state, attitude, 20, 0, hold);
      near(c.coordinator.observer.sightRate, 0);
    }
  }
});

test('relative hold locks once, trims on recovery and relatches only for a new intent', () => {
  const c = create();
  neutral(tick(c, 0, hold, 4.5));
  near(tick(c, 1, hold, 4.7).coordination.pdDistanceM, 0.7);
  const far = tick(c, 2, hold, 5.1);
  near(far.coordination.refN, -4.5);
  near(far.coordination.effectiveRefN, -4);
  near(far.coordination.pdDistanceM, 1.6);
  const back = tick(c, 3, hold, 4.25);
  assert.equal(back.coordination.rangeRecovery, false);
  near(back.coordination.effectiveRefN, -4);
  const relatch = tick(c, 4, { ...hold, intentId: 8 }, 4.25);
  assert.equal(relatch.reason, 'stationary');
  neutral(relatch);
});

test('MOVE preview changes the effective point without masking an inward boundary', () => {
  const c = create(), outward = { ...hold, mode: 'move', radialMps: .25 };
  const r = tick(c, 0, outward, 4.8);
  assert.ok(r.coordination.rangePreview && !r.coordination.rangeRecovery);
  near(r.coordination.refN, -4.8);
  near(r.coordination.effectiveRefN, -4);
  near(r.coordination.pdDistanceM, 1.3);
  c.reset();
  const inward = { ...outward, radialMps: -1 };
  tick(c, 0, inward, .65);
  const veto = tick(c, 1, inward, 6);
  assert.equal(veto.reason, 'range_boundary');
  neutral(veto);
});

test('mirrored crossings redirect one rear input per tick only with valid joint feedback', () => {
  for (const side of [-1, 1]) {
    for (const valid of [true, false]) {
      const c = create(), calls = [];
      const update = c.follow.update.bind(c.follow);
      c.follow.update = input => { calls.push(input.telemetry.uwb); return update(input); };
      tick(c, 0, hold, 3, { bearing: side * 100 });
      const r = tick(c, 1, hold, 3, { bearing: side * 110, pan: side * 125, checksum: valid });
      assert.equal(calls.length, 1);
      near(calls[0].distanceM, r.coordination.goalM);
      near(calls[0].followBearingDeg, r.coordination.pdBearingDeg);
      assert.ok(side * r.coordination.headingErrorDeg < 0);
      if (valid) {
        near(r.coordination.pdBearingDeg, side * 110);
        assert.equal(r.planner, 'bearing_turn');
        assert.ok(side * r.steeringDegrees > 0);
      } else near(r.coordination.pdBearingDeg, r.coordination.headingErrorDeg);
    }
  }
});

test('recovery never bypasses raw distance, stale observations, tag or raw intent checks', () => {
  for (const [reason, opt, d = world] of [
    ['holding_distance', { raw: .5 }], ['uwb_stale', { age: 451 }],
    ['decision_unavailable', { decisionAge: 1001 }], ['target_identity_changed', { tag: 8 }],
    ['intent_invalid', {}, hold]
  ]) {
    const c = create();
    assert.ok(tick(c, 0, world, 6).coordination.worldInterrupted);
    c.follow.update = () => assert.fail('vetoed request reached rear controller');
    const r = tick(c, 1, d, 6, opt);
    assert.equal(r.reason, reason);
    neutral(r);
  }
});

test('session reset clears recovery and disabling coordination retains original behavior', () => {
  const c = create();
  tick(c, 0, world, 6, { pan: 125 });
  c.reset();
  const fresh = tick(c, 1, { ...world, intentId: 0 }, 4.9);
  assert.equal(fresh.coordination.worldInterrupted, false);
  assert.equal(fresh.coordination.headroomSide, 0);
  neutral(fresh);
  for (const old of [create(false), new CinematographyExecutor(config)]) {
    for (let i = 0; i < 5; i++) neutral(tick(old, i, world, 6));
  }
});

test('untrusted or missing radio identity cannot initiate recovery, reacquisition retires old estimates', () => {
  for (const sensors of [[], [{ receiverId: 1, tagId: null }], [{ receiverId: 1, tagId: 7, measurementStatus: 'suspect' }]]) {
    const c = create();
    tick(c, 0, world, 6);
    const rejected = tick(c, 1, world, 6, { sensors });
    neutral(rejected);
    assert.equal(rejected.reason, 'uwb_measurement_untrusted');
    c.pauseDrive();
    assert.equal(tick(c, 2, world, 4.9).coordination.worldInterrupted, false);
    assert.equal(tick(c, 3, world, 5.3, { tag: 9 }).reason, 'target_identity_changed');
  }
});

test('stereo keeps its original hold behavior without a UWB tag', () => {
  const r = tick(create(), 0, world, 6, {source:'stereo', sensors:[]});
  assert.equal(r.safe, true);
  assert.equal(r.executedMode, 'stop');
  assert.equal(r.coordination, undefined);
  neutral(r);
});

test('cinema ignores dashboard channel substitutions, partial, stale and mismatched FCU samples', () => {
  const server = readFileSync(new URL('../backend/server.js', import.meta.url), 'utf8');
  const source = server.match(/^function sharedUwbControlTelemetry\([^]*?^}/m)[0];
  const motor = (channel, outputUpdatedAt = 1000) => ({channel, outputPwm: 1800, outputUpdatedAt});
  const pair = {left:motor(1), right:motor(3)};
  const ctx = { JETSON_UWB_ONLY:true, UWB_USB_ENABLED:true, directUwbGuidance:true,
    systemState:{telemetry:{uwb:{}},hardware:{motors:pair}}, uwbOnlyTelemetry:t=>t,
    stabilizeBeaconUwb:(_,u)=>u, smoothedUwbOutput:{controlView:u=>u}, pwmFeedback, cinemaMotorSample:pair };
  const sample = vm.runInNewContext('('+source+')',ctx);
  assert.equal(sample(1050,false,true).surgeFeedback.at, 1000);
  for (const raw of [null, {left:motor(1)}, {left:motor(3),right:motor(1)},
    {left:motor(1),right:motor(3,999)}, {left:motor(1,750),right:motor(3,750)}]) {
    ctx.cinemaMotorSample = raw;
    assert.equal(sample(1050,false,true).surgeFeedback, null);
  }
});

test('execution log distinguishes takeover and release inside a single PPO observation', () => {
  const events = [];
  let i = 0;
  const c = create();
  const session = new CinematographySession({ defaultVisionEnabled:false,
    clock:()=>10000+i*50, blocker:()=>null, leaseMs:500, reset(){},
    event:(name,fields)=>{ if (name==='execution') events.push(fields); },
    execute:d=>tick(c,i,d,[4.9,5.2,5.2,4.35][i]) });
  Object.assign(session,{ phase:'running', decision:world, decisionTime:10000, decisionFrameId:4 });
  for (; i<4; i++) session.tick();
  assert.ok(events.every(e=>e.intent_id===7 && e.requested_mode==='world_hold' && e.frame_id===4));
  assert.ok(events.some(e=>e.coordination.worldInterrupted && e.executed_intent==='relative_hold'));
  assert.equal(events.at(-1).coordination.executionIntentId, 2);
  assert.equal(session.state().executed_mode, 'STOP');
});

test('UWB MOVE cannot accumulate a hidden outward radius behind the station limit', () => {
  for (const side of [-1, 1]) {
    const c = new CinematographyExecutor(config, {}, { coordinationEnabled: true,
      axis: { track_max_accel_dps2: 8, track_brake_accel_dps2: 80 } });
    const pos = { bearing: 80 * side, pan: 80 * side };
    let r;
    for (let i = 0; i <= 201; ++i) {
      const d = Object.freeze({ ...world, mode: 'move', intentId: i <= 200 ? 7 : 8,
        event: i === 0 || i === 201 ? 'reselect' : 'continue', radialMps: i === 201 ? -1 : 1 });
      r = tick(c, i, d, 3, pos);
      if (i === 200) near(Math.hypot(r.coordination.effectiveRefN, r.coordination.effectiveRefE), 4);
    }
    near(Math.hypot(r.coordination.effectiveRefN, r.coordination.effectiveRefE), 3.95);
    near(r.coordination.pdDistanceM, 1.45);
    assert.equal(r.intentId, 8);
  }
});

test('UWB radius feedback retains the tangential direction and leaves stereo untouched', () => {
  for (const source of ['uwb', 'stereo']) {
    const c = create();
    const pos = { source, bearing: 15, pan: 15 };
    tick(c, 0, { ...world, mode:'move', radialMps:1, tangentialMps:.4 }, 4, pos);
    const a = tick(c, 1, { ...world, event:'continue', mode:'move', radialMps:1, tangentialMps:.4 }, 4, pos);
    const p = a.referenceOffsetNE;
    const angle = (15 - 180) * Math.PI / 180 - .4 * .05 / 4;
    const radius = source === 'uwb' ? 4 : 4.05;
    near(p.north, radius * Math.cos(angle));
    near(p.east, radius * Math.sin(angle));
  }
});

test('holds and zero station increments never command a pivot, including near the preview range', () => {
  for (const decision of [world, hold, { ...hold, mode: 'move' }]) {
    for (const sign of [-1, 1]) for (const range of [3, 4.8]) {
      const c = create();
      for (let i = 0; i < 40; ++i) {
        const r = tick(c, i, decision, range, { bearing: 120 * sign });
        assert.equal(r.coordination.headroomSide, sign);
        assert.equal(r.safe, true);
        neutral(r);
      }
    }
  }
});

test('zero MOVE keeps its station and still recovers when the measured range exceeds 5 m', () => {
  const c = create(), d = { ...hold, mode: 'move' };
  for (let i = 0; i <= 100; ++i) {
    const r = tick(c, i, d, 3 + .025 * i);
    near(r.coordination.refN, -3);
    assert.equal(r.coordination.rangeRecovery, i > 80);
    if (i > 80) {
      assert.ok(r.throttlePercent > 0);
      assert.equal(r.steeringDegrees, 0);
      near(r.coordination.effectiveRefN, -3);
    }
  }
  neutral(tick(c, 101, d, 5.6, {raw: .55}));
  const shifted = create();
  const move = { ...d, radialMps: .4 };
  tick(shifted, 0, move, 3);
  for (let i = 1; i <= 10; ++i) tick(shifted, i, move, 3);
  const next = tick(shifted, 11, { ...d, intentId: 8 }, 3);
  near(next.coordination.refN, -3.2);
  const latched = tick(shifted, 12, { ...hold, intentId: 9 }, 3);
  near(latched.coordination.refN, -3);
});

test('close lateral turn bounds speed and motor demand, and vetoes loss or excessive output', () => {
  for (const sign of [-1, 1]) {
    const c = create();
    tick(c, 0, hold, 1.2, {bearing: sign * -45});
    const opt = { bearing: sign * 45 };
    for (let i = 1; i <= 40; i++) {
      const r = tick(c, i, hold, 1.2, opt), a = r.coordination;
      assert.equal(r.planner, 'bearing_turn');
      assert.ok(a.nominalTurnMps > a.turnReferenceMps && a.requiredM < a.freeRangeM);
      assert.ok(r.throttlePercent > 0 && r.throttlePercent <= a.turnThrottleCapPercent + 1e-10);
      assert.ok(Math.abs(r.steeringDegrees) <= .45 * r.throttlePercent + 1e-10);
    }
    for (const [i,fb] of [null, {at: 11800, duty: 0, steadyMps: 0}, {at: 13000, duty: 0, steadyMps: 0}].entries()) {
      const r = tick(c, 41+i, hold, 1.2, { ...opt, fb });
      assert.equal(r.reason, 'turn_feedback_unavailable');
      neutral(r);
    }
    const high = tick(c, 44, hold, 1.2, {...opt, fb:{at:12200,duty:1,steadyMps:1.3065}});
    assert.equal(high.reason, 'braking_margin');
    neutral(high);
    const nearRaw = tick(c, 45, hold, 1.2, { ...opt, raw: .70 });
    assert.equal(nearRaw.reason, 'braking_margin');
    neutral(nearRaw);
    const close = tick(c, 46, hold, .8, opt);
    assert.equal(close.reason, 'braking_margin');
    neutral(close);
  }
});
