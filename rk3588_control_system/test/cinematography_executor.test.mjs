import test from 'node:test';
import assert from 'node:assert/strict';
import { CinematographyExecutor, composeCinemaGimbalRate } from '../backend/cinematography_executor.js';

import { UwbFollowController } from '../backend/uwb_follow.js';
import { advanceStation, rearGoal } from '../backend/cinematography_drive.js';

const config = { jetson_uwb_only: true, rear_stabilization_enabled: true,
  following_distance_m: 0.5, safety_distance_m: 0.3, arc_follow: { enabled:true }, bearing_sign: 1, bearing_scale: 1, bearing_offset_deg: 0, commissioning_speed_mps: 0.8,
  traditional_heading_gain: 1, range_deadband_m: 0.05, steering_slew_deg_s: 90 };
function telemetry(at, { range = 5, yaw = 0, azimuth = 0, rate = 0 } = {}) {
  return { armed: true, flightMode: 'MANUAL', pilotSteering: { ready: true, type: 0 },
    uwb: { measurementStatus: 'trusted', online: true, fresh: true, distanceM: range,
      azimuthDeg: azimuth, measurementUpdatedAt: at, sensors: [{ receiverId: 1, tagId: 7, valid: true }] },
    attitude: { yaw, yawRateDegS: rate, updatedAt: at } };
}
function decision(fields = {}) {
  return { intentId: 0, event: 'reselect', mode: 'relative_hold', radialMps: 0, tangentialMps: 0,
    yawDps: 1.5, pitchDps: 0.75, ...fields };
}
function step(controller, at, sample, t = telemetry(at), gimbalYawDeg = 0) {
  return controller.step({ connected: true, now: at, decisionAt: at - 15,
    telemetry: t, decision: sample, gimbalYawDeg });
}

const profile = { ...config, max_speed_mps: 2, commissioning_speed_mps: 2,
  relative_throttle_limit_percent: 90, relative_throttle_accel_percent_s: 30,
  relative_throttle_decel_percent_s: 45, relative_steering_limit_deg: 18,
  bearing_stop_deg: 55, steering_slew_deg_s: 9, max_yaw_rate_deg_s: 14,
  range_gain: 1.2, target_speed_alpha: 0.35, uwb_timeout_ms: 450,
  traditional_heading_gain: 0.85, traditional_yaw_rate_damping: 0.6 };
const moving = fields => decision({ mode: 'move', radialMps: -0.8, ...fields });

test('onboard world hold stops the boat in place instead of latching a relative station', () => {
  const c = new CinematographyExecutor(config);
  const d = decision({ mode: 'world_hold' });
  const first = step(c, 10000, d);
  assert.equal(first.originalMode, 'world_hold'); assert.equal(first.executedMode, 'stop');
  assert.equal(first.safe, true); assert.equal(first.throttlePercent, 0);
  assert.equal(first.steeringDegrees, 0); assert.equal(first.referenceOffsetNE, null);
  // Continued and reselected world holds also stay stopped even as the swimmer moves.
  const followed = step(c, 10100, { ...d, event: 'continue' }, telemetry(10100, { range: 5.4 }));
  assert.equal(followed.executedMode, 'stop'); assert.equal(followed.throttlePercent, 0);
  assert.equal(followed.steeringDegrees, 0); assert.equal(followed.referenceOffsetNE, null);
  const renewed = step(c, 10200, { ...d, intentId: 1 }, telemetry(10200, { range: 5.4 }));
  assert.equal(renewed.executedMode, 'stop'); assert.equal(renewed.throttlePercent, 0);
});

test('gimbal headroom alone never creates motion', () => {
  const c = new CinematographyExecutor(config), d = decision();
  step(c, 10000, d);
  const side = step(c, 10100, d, telemetry(10100), 125);
  assert.equal(side.steeringDegrees, 0);
  assert.equal(side.throttlePercent, 0);
  assert.equal(step(c, 10200, d, telemetry(10200), 113).throttlePercent, 0);
  assert.equal(step(c, 10300, d, telemetry(10300), 109).throttlePercent, 0);
});

test('legacy measurement clocks, integrity and calibrated bearing agree with board follow semantics', () => {
  const c = new CinematographyExecutor({ ...config, bearing_sign: -1, bearing_scale: 0.8, bearing_offset_deg: -5 });
  const t = telemetry(10000, { azimuth: 10 }); t.uwb.updatedAt = 10000; delete t.uwb.measurementUpdatedAt;
  const first = step(c, 10000, decision(), t);
  assert.equal(first.bearingDeg, -13);
  const reissued = telemetry(10100, { yaw: 10 }); reissued.uwb.measurementUpdatedAt = 10000;
  assert.deepEqual(step(c, 10100, decision(), reissued).actualOffsetNE, first.actualOffsetNE);
  const missing = { ...t, uwb: { ...t.uwb, measurementUpdatedAt: null, updatedAt: 10100 } };
  assert.equal(step(c, 10100, decision(), missing).reason, 'uwb_stale');
  t.uwb.updatedAt = 9950;
  assert.equal(step(c, 10100, decision(), t).reason, 'uwb_clock_reversed');
});

test('live supervision vetoes raw near range, invalid range, stale measurements or policy, identity change and FCU loss', () => {
  for (const [reason, change] of [
    ['uwb_stale', t => { t.uwb.measurementUpdatedAt -= 1000; }],
    ['uwb_stale', t => { t.uwb.distanceM = null; }],
    ['uwb_untrusted', t => { t.uwb.sensors[0].occlusionDiagnostics = { state: 'recovering' }; }],
    ['holding_distance', t => { Object.assign(t.uwb.sensors[0], { rawDistanceM: 0.49, rawDistanceUpdatedAt: 10200 }); }],
    ['holding_distance', t => { t.uwb.distanceM = 0.6; }],
    ['imu_stale', t => { t.attitude.updatedAt -= 1000; }],
    ['target_identity_changed', t => { t.uwb.sensors[0].tagId = 8; }],
    ['armed_required', t => { t.armed = false; }],
    ['manual_required', t => { t.flightMode = 'AUTO'; }],
    ['pilot_steering_not_ready', t => { t.pilotSteering.ready = false; }]
  ]) {
    const c = new CinematographyExecutor(config);
    const d = decision({ mode: 'move', radialMps: -1.0 });
    step(c, 9700, d); step(c, 9800, d); step(c, 9900, d); step(c, 10000, d); assert.ok(step(c, 10100, d).throttlePercent > 0);
    const t = telemetry(10200);
    change(t);
    const output = step(c, 10200, d, t);
    assert.equal(output.reason, reason); assert.equal(output.safe, reason === 'holding_distance');
    if (reason === 'holding_distance') assert.equal(output.executedMode, 'stop');
    assert.equal(output.throttlePercent, 0); assert.equal(output.steeringDegrees, 0);
  }
  const c = new CinematographyExecutor(config);
  assert.equal(c.step({ now: 12000, decisionAt: 10000, decision: decision(), connected: true,
    telemetry: telemetry(12000) }).reason, 'decision_unavailable');
  assert.equal(step(c, 10000, decision({ yawDps: NaN })).reason, 'decision_unavailable');
});

test('image-servo plus policy honors absolute and rate paths, bounded axes, feedback age and dry-run', () => {
  const feedback = { updatedAt: 10000, checksumValid: true, yawDeg: 20, pitchDeg: 5 };
  const execution = { safe: true, gimbalYawResidualDegS: 1.5, gimbalPitchResidualDegS: 1 };
  const limits = { yawMinDeg: -135, yawMaxDeg: 135, pitchMinDeg: 0, pitchMaxDeg: 90 };
  const compose = (base, f = feedback, e = execution) => composeCinemaGimbalRate({ now: 10000, base,
    feedback: f, execution: e, axis: { max_rate_dps: 30 }, beacon: { yaw_gain: 2, pitch_gain: 3 }, limits });
  const image = compose({ x: 4, y: 2, gated: false, stale: false });
  assert.equal(image.x, 5.5); assert.equal(image.y, 1);
  const centered = compose({ x: 0, y: 0, gated: true, stale: false });
  assert.equal(centered.x, 1.5); assert.equal(centered.y, -1);
  const beacon = compose({ absoluteAngle: true, commandYawDeg: 25, commandPitchDeg: 10 });
  assert.equal(beacon.x, 11.5); assert.equal(beacon.y, 14);
  assert.equal(compose({ x: 3, y: 0 }, { ...feedback, yawDeg: 135, pitchDeg: 0 }).x, 0);
  assert.equal(compose({ x: 3, y: 0 }, { ...feedback, yawDeg: 135, pitchDeg: 0 }).y, 0);
  assert.equal(compose({ x: 3, y: 0, dryRun: true }).x, 0);
  assert.equal(compose({ x: 3, y: 0, stale: true }).y, 0);
  assert.equal(compose({ x: 3, y: 0 }, { ...feedback, updatedAt: 9800, checksumValid: false }).x, 0);
  assert.equal(compose({ x: 3, y: 0 }, { ...feedback, updatedAt: 9500 }).reason, 'gimbal_feedback_stale');
});

test('stereo uses the identical station interface and stale stereo never requests an arc', () => {
  const c = new CinematographyExecutor(profile), d = moving({ radialMps: 0, tangentialMps: 1 });
  const frame = at => ({ ...telemetry(at), positionSource: 'stereo' });
  step(c, 9900, d, frame(9900));
  const out = step(c, 10100, d, frame(10100));
  assert.ok(out.drive.arcActive && out.throttlePercent > 0);
  const stale = step(c, 11000, d, frame(10100));
  assert.equal(stale.reason, 'stereo_unavailable');
  assert.equal(stale.throttlePercent, 0); assert.equal(stale.steeringDegrees, 0);
});

test('fresh raw or fused near distances override a permissive position without replacing the trajectory', () => {
  const d = moving({ radialMps: 0, tangentialMps: 1 });
  for (const sensor of ['raw', 'fused', 'receiver']) {
    const c = new CinematographyExecutor(profile);
    step(c, 9900, d);
    assert.ok(step(c, 10100, d).throttlePercent > 0);
    const t = telemetry(10200);
    if (sensor === 'fused') Object.assign(t.uwb, { fusedSafetyDistanceM: 0.61, fusedSafetyUpdatedAt: 10200 });
    else Object.assign(sensor === 'raw' ? t.uwb : t.uwb.sensors[0], { rawDistanceM: 0.61, rawDistanceUpdatedAt: 10200 });
    const out = step(c, 10200, d, t);
    assert.equal(out.reason, 'holding_distance'); assert.equal(out.distanceM, 5);
    assert.equal(out.throttlePercent, 0); assert.equal(out.steeringDegrees, 0);
    assert.equal(c.follow.relativeImuControl.cruise, 0);
    assert.equal(step(c, 10300, d, telemetry(10300, { range: 0.72 })).reason, 'holding_distance');
    assert.equal(step(c, 10400, d).throttlePercent, 0);
  }
});

test('zero motion clears a prior moving station and repeated timestamps cannot hide closure', () => {
  const c = new CinematographyExecutor(profile);
  const d = moving();
  step(c, 9900, d);
  const duplicate = telemetry(10100, { range: 4.9 });
  duplicate.uwb.measurementUpdatedAt = 9900;
  step(c, 10100, d, duplicate);
  const fresh = step(c, 10200, d, telemetry(10200, { range: 4.9 }));
  assert.ok(fresh.rangeRateMps < -0.1);
  for (let i = 3; i < 12; i++) step(c, 10000 + i * 100, d);
  const stop = step(c, 11200, moving({ radialMps: 0 }));
  assert.equal(stop.executedMode, 'stop'); assert.equal(stop.referenceOffsetNE, null);
  assert.equal(stop.throttlePercent, 0); assert.equal(stop.steeringDegrees, 0);
  assert.equal(c.follow.relativeImuControl.cruise, 0);
});


test('PPO speed to polar station conversion uses only elapsed time and accounts for stand-off', () => {
  const station = {north:-5,east:0}, d = moving({radialMps:-1});
  const p = advanceStation(station, d, 1);
  assert.deepEqual(station,{north:-5,east:0});
  const g = rearGoal(p,station,0,0.5);
  assert.ok(Math.abs(g.distanceM-1.5)<1e-8);
  assert.ok(Math.abs(g.bearingDeg)<1e-8);
  assert.equal(rearGoal(station,station,90,0.5).distanceM,0.5);
  for (const sign of [-1,1]) {
    const q=advanceStation(station, moving({radialMps:0,tangentialMps:sign}), 1);
    assert.ok(Math.abs(Math.hypot(q.north,q.east)-5)<1e-8);
    assert.ok(sign*q.east>0);
  }
});

test('station displacement is independent of UWB sample rate with 2 Hz policy and 20 Hz control', () => {
  for (const period of [50,100,200]) {
    const c=new CinematographyExecutor(profile), d=moving({radialMps:-0.2});
    let out;
    for (let i=0; i<=4000; i+=50) {
      const now=10000+i;
      const t=telemetry(now); t.uwb.measurementUpdatedAt=now-i%period;
      out=c.step({now,decisionAt:now-i%500,connected:true,telemetry:t,decision:d});
      assert.ok(out.safe);
      assert.equal(out.drive.timing.measurementAdvanced,i%period===0);
      assert.equal(out.drive.timing.measurementAgeMs,i%period);
      assert.equal(out.drive.timing.decisionAgeMs,i%500);
    }
    assert.ok(Math.abs(out.referenceOffsetNE.north+4.2)<1e-7);
    assert.ok(Math.abs(out.goal.distanceM-1.3)<1e-7);
  }
});

test('every nonzero demand matches an independent rear instance, without simulated sensor writes', () => {
  for (const [radial,tangent] of [[-0.8,0],[0,0.8],[0,-0.8]]) {
    const c=new CinematographyExecutor(profile);
    const rear=new UwbFollowController({...profile,execution_mode:'relative_imu',manual_propulsion:'single_side'});
    const d=moving({radialMps:radial,tangentialMps:tangent});
    let peak=0, turn=0;
    step(c, 10000, d);
    for (let i=1; i<=35; i++) {
      const now=10000+i*100;
      const t=telemetry(now); const original=structuredClone(t);
      const out=step(c,now,d,t,130);
      assert.deepEqual(t,original);
      assert.equal(out.distanceM,5); assert.equal(out.bearingDeg,0);
      const g=out.goal;
      assert.ok(g && g.errorM>0);
      const u={...t.uwb,distanceM:g.distanceM,followBearingDeg:g.bearingDeg};
      const expected=rear.update({now,telemetry:{...t,uwb:u},connected:true});
      assert.equal(out.throttlePercent,expected.throttlePercent);
      assert.equal(out.steeringDegrees,expected.steeringDegrees);
      peak=Math.max(peak,out.throttlePercent);
      turn=Math.max(turn,Math.sign(tangent)*out.steeringDegrees);
    }
    assert.ok(peak>13.5);
    if(tangent)assert.ok(turn>0);
  }
});

test('relative hold keeps the chosen NE offset through a hull turn and relatches on reselection', () => {
  const c=new CinematographyExecutor(profile),d=decision();
  const initial=step(c,10000,d);
  const out=step(c,10100,d,telemetry(10100,{range:5.5,yaw:90,azimuth:-90}));
  assert.deepEqual(out.referenceOffsetNE,initial.referenceOffsetNE);
  assert.ok(Math.abs(out.goal.bearingDeg+90)<1e-8);
  assert.equal(out.goal.distanceM,1);
  assert.equal(out.planner,'bearing_turn');
  assert.ok(out.steeringDegrees<0 && out.throttlePercent>0);
  const relatch=step(c,10200,{...d,intentId:1},telemetry(10200,{range:5.5}));
  assert.deepEqual(relatch.referenceOffsetNE,relatch.actualOffsetNE);
  assert.equal(relatch.throttlePercent,0);
});

test('real 0.5 m exclusion plus uncertainty and hysteresis are independent of the rear input', () => {
  const c=new CinematographyExecutor(profile), d=decision();
  const at=(i,range)=>step(c,10000+100*i,d,telemetry(10000+100*i,{range}));
  assert.equal(at(0,2).reason,'stationary');
  assert.ok(at(1,2.5).throttlePercent>0);
  for(const [i,r] of [[2,0.5],[3,0.62],[4,0.7],[5,0.77]]) {
    const out=at(i,r); assert.equal(out.reason,'holding_distance');
    assert.equal(out.throttlePercent,0); assert.equal(out.steeringDegrees,0);
  }
  assert.equal(at(6,0.78).reason,'stationary');
  const t=telemetry(10700,{range:4});
  t.uwb.sensors[0].filterUncertaintyM=0.25;
  Object.assign(t.uwb,{rawDistanceM:0.73,rawDistanceUpdatedAt:10700});
  assert.equal(step(c,10700,d,t).reason,'holding_distance');
});

test('actual rapid closure vetoes a lateral request while a directly aft station stays neutral', () => {
  const c=new CinematographyExecutor(profile);
  const d=moving({radialMps:0,tangentialMps:1});
  step(c,10000,d,telemetry(10000,{range:1.9}));
  const near=step(c,10100,d,telemetry(10100,{range:1.5}));
  assert.equal(near.reason,'braking_margin'); assert.equal(near.throttlePercent,0);
  c.reset();
  const aft=moving({radialMps:0.8});
  step(c,11000,aft);
  const out=step(c,11100,aft);
  assert.equal(out.reason,'ambiguous_turn'); assert.equal(out.throttlePercent,0);
  c.reset();
  const hold=decision();
  step(c,12000,hold,telemetry(12000,{range:9.2}));
  assert.equal(step(c,12100,hold,telemetry(12100,{range:9.2})).throttlePercent,0);
});
