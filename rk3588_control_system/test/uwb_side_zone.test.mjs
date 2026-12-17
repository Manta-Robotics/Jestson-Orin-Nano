import { TraditionalDualMotorLimiter } from '../backend/traditional_dual_motor.js';
import test from 'node:test';
import assert from 'node:assert/strict';
import { UwbSideFollowController, sideZoneAlong } from '../backend/uwb_side_follow_jetson.js';

function acquire(mode, offset, tolerance = 30, coverage = 180, angle = 90, config = {}) {
  const controller = new UwbSideFollowController({
    bearing_sign: 1, bearing_scale: 1, bearing_offset_deg: 0,
    side_receiver_fov_half_deg: coverage, safety_distance_m: 0.3,
    uwb_timeout_ms: 450, relative_steering_limit_deg: 18, ...config,
  });
  controller.setMode(mode, 2, angle, tolerance);
  const y = mode === 'left' ? 2 : -2;
  let result, telemetry;
  for (let i = 0; i <= 26; i++) {
    const at = 10000 + i * 100;
    const x = offset + (i - 26) * .035;
    telemetry = {
      armed: true, flightMode: 'MANUAL', pilotSteering: { ready: true, type: 0 },
      attitude: { yaw: 0, yawRateDegS: 0, updatedAt: at },
      uwb: {
        online: true, fresh: true, distanceM: Math.hypot(x, y), azimuthDeg: Math.atan2(y, x) * 180 / Math.PI,
        measurementUpdatedAt: at, measurementStatus: 'trusted', activeReceiverIds: [1],
        sensors: [{ receiverId: 1, tagId: 42, valid: true }],
      },
    };
    result = controller.update({ now: at, connected: true, telemetry });
  }
  return { result, controller, telemetry };
}

test('side sector narrows near the centerline and cannot grow indefinitely at range', () => {
  assert.ok(Math.abs(sideZoneAlong(2, 2, 30) - 1) < 1e-8);
  assert.ok(sideZoneAlong(2, 0.5, 30) < 0.30);
  assert.equal(sideZoneAlong(2, -1, 30), 0);
  assert.ok(sideZoneAlong(2, 30, 30) <= 1);
});

function measurements() {
  const { controller } = acquire('left', .3);
  const data = { source: 'USB_SERIAL', online: true, transport: {connected: true}, fresh: true,
    measurementUpdatedAt: 14100, distanceM: 3.7, azimuthDeg: -42, measurementStatus: 'trusted',
    streamId: 15, activeReceiverIds: [1], sensors: [{ receiverId: 1, tagId: 42, valid: true,
      rawObservation: { at: 14100, distanceM: 2, azimuthDeg: -90 } }] };
  const points = [0,1,2,3,4].map(i=>({ accepted:true, stream:15, receiver:1, tag:42, at:14000+i*25,
    distanceM:i===3?4.5:2, rawAzimuthDeg:i===3?-17:-90 }));
  return {controller, data, points};
}

test('the USB window never replaces the shared position or capture clock', () => {
  const {controller,data,points}=measurements();
  const filtered=controller.zoneMeasurement(data,points,14130);
  assert.equal(filtered.distanceM,data.distanceM);
  assert.equal(filtered.azimuthDeg,data.azimuthDeg);
  assert.equal(filtered.zoneAt,14100);
  assert.equal(filtered.zoneSamples,5);
  assert.equal(filtered.measurementUpdatedAt,14100);
  assert.equal(data.distanceM,3.7);
  assert.deepEqual(controller.zoneMeasurement(data,points,14220),filtered);
});

test('a side window cannot refresh disconnected, quarantined, stale, replayed or vetoed coordinates', () => {
  const {controller,data,points}=measurements();
  for (const changed of [{transport:{connected:false}}, {measurementStatus:'quarantined'}, {online:false},
      {fresh:false}, {distanceM:.15}, {rejectionReason:'target_identity_changed'}, {measurementUpdatedAt:12000},
      {measurementUpdatedAt:15000}, {activeReceiverIds:[2]}]) {
    const p={...data,...changed};
    assert.equal(controller.zoneMeasurement(p,points,14120),p);
  }
  assert.equal(controller.zoneMeasurement({...data,streamId:19},points,14120).zoneSamples,0);
  for(const field of [{tag:777},{receiver:2},{accepted:false},{stream:19}]) {
    const samples=points.map(x=>({...x,...field}));
    const m=controller.zoneMeasurement(data,samples,14120);
    assert.equal(m.zoneSamples,0);
    assert.equal(m.distanceM,data.distanceM);
    assert.equal(m.measurementUpdatedAt,data.measurementUpdatedAt);
  }
});

test('raw angles across 180 degrees cannot move an admitted stern bearing', () => {
  const {controller,data,points}=measurements();
  const azimuths=[179,-179,178,-178,180];
  points.forEach((p,i)=>{p.rawAzimuthDeg=azimuths[i]});
  data.azimuthDeg=-178;
  assert.equal(controller.zoneMeasurement(data,points,14120).azimuthDeg,-178);
});

for (const side of ['left', 'right']) {
  test(side + ' matches pace without centering a small fore or aft offset', () => {
    for (const x of [-.18, .18]) {
      const { result } = acquire(side, x);
      assert.equal(result.reason, 'side_tracking');
      assert.ok(result.sideFormation.freeAlongM > .39);
      assert.equal(result.sideFormation.alongErrorM, 0);
      assert.equal(result.sideFormation.locked, true);
      assert.ok(result.throttlePercent >= 0);
    }
  });
  test(side + ' begins correcting before the edge and does not lock when far behind', () => {
    const { result: inside } = acquire(side, .80);
    const { result: outside } = acquire(side, 1.7);
    assert.ok(inside.sideFormation.alongErrorM > 0);
    assert.equal(inside.sideFormation.locked, true);
    assert.equal(outside.sideFormation.locked, false);
    assert.ok(outside.sideFormation.alongErrorM > inside.sideFormation.alongErrorM);
  });
  test(side + ' respects narrow tolerance and limited receiver coverage', () => {
    for (const [tol, coverage] of [[10, 180], [30, 125]]) {
      const { result } = acquire(side, .25, tol, coverage);
      assert.equal(result.reason, 'side_tracking');
      assert.equal(result.sideFormation.freeAlongM, undefined);
    }
  });
  test(side + ' requests neutral on UWB loss even inside the sector', () => {
    const { controller, telemetry } = acquire(side, .22);
    telemetry.uwb.fresh = false;
    telemetry.attitude.updatedAt = 12700;
    const result = controller.update({ now: 12700, connected: true, telemetry });
    assert.equal(result.throttlePercent, 0);
    assert.equal(result.steeringDegrees, 0);
  });
}

// A rotating frame with a moving lead exercises the full control branch.
// Roll/pitch, GPS and the simulator's true position are not controller inputs.
function cornerCommands(mode) {
  const { controller, telemetry } = acquire(mode, .25, 30, 180, 90, {
    commissioning_mode: true, commissioning_speed_mps: 2, max_speed_mps: 2,
    relative_throttle_limit_percent: 90, steering_slew_deg_s: 26, relative_throttle_accel_percent_s: 59,
  });
  const motors = new TraditionalDualMotorLimiter({throttle_limit:90, steering_limit:18, throttle_span:100,
    steering_span:45, steering_slew_deg_s:26, throttle_accel_percent_s:59, throttle_decel_percent_s:45});
  const side = mode === 'left' ? 1 : -1;
  const commands = [];
  telemetry.positionSource = 'uwb';
  for (let i = 0; i < 48; ++i) {
    const t = i / 10;
    const at = 12700 + i * 100;
    const x = .25 + .68 * Math.sin(t * 1.32);
    const y = side * (2.12 + .43 * Math.sin(t * 1.7));
    telemetry.attitude = { yaw: side * 18 * Math.sin(t), yawRateDegS: side * 18 * Math.cos(t), updatedAt: at };
    Object.assign(telemetry.uwb, {
      measurementUpdatedAt: at, zoneAt: at - 50, directControl: true,
      distanceM: Math.hypot(x, y), azimuthDeg: Math.atan2(y, x) * 180 / Math.PI,
    });
    const q = controller.update({ now: at, telemetry, connected: true });
    assert.ok(Number.isFinite(q.throttlePercent) && Number.isFinite(q.steeringDegrees));
    assert.ok(q.throttlePercent >= 0 && q.throttlePercent <= controller.config.relativeThrottleLimitPercent);
    assert.ok(Math.abs(q.steeringDegrees) <= controller.config.relativeSteeringLimitDeg);
    motors.setTarget({throttle: q.throttlePercent, steering: q.steeringDegrees, allowInnerStop:q.sidePivot===true});
    const command = motors.step(at);
    assert.ok(motors.motors.left >= 0 && motors.motors.right >= 0);
    commands.push([command.throttle, side * command.steering]);
    controller.trackApplied(command.throttle, command.steering);
  }
  controller.reset();
  assert.equal(controller.zoneMotion, null);
  return commands;
}

test('mirrored cornering has matching forward drive and opposite steering', () => {
  const left = cornerCommands('left');
  const right = cornerCommands('right');
  assert.ok(left.some(([t,s]) => t > 5 && Math.abs(s) > 2));
  for (let i = 0; i < left.length; ++i) {
    assert.ok(Math.abs(left[i][0] - right[i][0]) < 1e-6);
    assert.ok(Math.abs(left[i][1] - right[i][1]) < 1e-6);
  }
});

test('a replayed observation cannot change the estimated target velocity', () => {
  const {controller, telemetry} = acquire('left', .24);
  const snapshot = structuredClone(controller.zoneMotion.samples);
  const before = { ...controller.zoneMotion.lead };
  telemetry.attitude.updatedAt += 70;
  controller.update({ now: telemetry.attitude.updatedAt, connected: true, telemetry });
  assert.deepEqual(controller.zoneMotion.samples, snapshot);
  assert.deepEqual(controller.zoneMotion.lead, before);
});

import { TraditionalManualPropulsion } from '../backend/traditional_manual_propulsion.js';

const simulatedPilot = { armed:true, flightMode:'MANUAL', pilotSteering:{ ready:true, type:3 } };

function runPivot({mode, sign=1, enabled=true, reason='side_tracking', telemetry=simulatedPilot}) {
  const drive = new TraditionalManualPropulsion({
    throttle_limit:90, steering_limit:18, throttle_span:100, steering_span:45,
    steering_slew_deg_s:32, throttle_accel_percent_s:54, throttle_decel_percent_s:45
  });
  drive.reset(100);
  const result = { safe:true, followMode:mode, reason, throttlePercent:34, steeringDegrees:sign*15.3,
    sidePivot:enabled };
  for(let i=1;i<=15;i++){
    drive.update({connected:true, now:100+i*100, result, telemetry});
    const {left,right} = drive.limiter.motors;
    assert.ok(Math.min(left,right)>=0 && Math.max(left,right)<=90);
  }
  return drive.limiter.motors;
}

test('only an explicit side pivot may stop the inner propeller while tracking',()=>{
  for(const [mode,sign] of [['left',-1],['right',1]]) {
    const m=runPivot({mode,sign});
    assert.ok(Math.min(m.left,m.right)<1e-6);
    assert.ok(Math.max(m.left,m.right)>65);
    assert.equal(m.left>m.right,sign>0);
    assert.deepEqual(runPivot({mode:'side',sign}),m);
    for(const option of [{enabled:false},{mode:'rear'},{reason:'side_reacquiring'}]){
      const m=runPivot({mode,sign,...option});
      assert.ok(m.left>0 && m.right>0);
    }
  }
});

test('pivot request remains neutral on a distance hold, disarming or mode loss',()=>{
  for(const opt of [{reason:'holding_distance'}, {telemetry:{...simulatedPilot,armed:false}},
                    {telemetry:{...simulatedPilot,flightMode:'HOLD'}}]){
    assert.deepEqual(runPivot({mode:'left',...opt}),{left:0,right:0});
  }
});

for(const mode of ['left','right']) {
  test(mode+' changes flank once on a sustained opposing course and retains it through a short gap', ()=>{
    const {controller}=acquire(mode,.3);
    const sign=mode==='left'?1:-1;
    const pos={x:.25,y:2*sign};
    const direction=()=>Math.sign(controller.referenceSettings().desiredBearingDeg);
    const update=(t,x,ready=true)=>controller.chooseFlank(t,{x,y:0},pos,ready);
    const near=controller.relativeImuControl;
    near.coastUntil=16000;
    for(let k=0;k<5;k++)update(13000+k*100,-.9);
    assert.equal(direction(),-sign);
    assert.equal(near.coastUntil,null);
    for(let k=0;k<15;k++)update(13500+k*100,1);
    assert.equal(direction(),-sign);
    controller.lastPoweredSample={at:15000};
    controller.startPositionRecovery(15100);
    assert.equal(direction(),-sign);
    for(let k=0;k<6;k++)update(18100+k*100,1);
    assert.equal(direction(),sign);
    controller.reset();
    assert.equal(direction(),sign);
  });
  test(mode+' ignores isolated, repeated, noisy, slow and untrusted side changes',()=>{
    const {controller}=acquire(mode,.3);
    const sign=mode==='left'?1:-1;
    const pos={x:0,y:2*sign};
    const update=(t,x,ready=true)=>controller.chooseFlank(t,{x,y:0},pos,ready);
    for(let k=0;k<8;k++) update(13000,-1);
    for(let k=0;k<8;k++) update(13500+k*100,-.32);
    for(let k=0;k<8;k++) update(14500+k*100,-.85,false);
    for(let k=0;k<8;k++) update(15500+k*100,k%2?1:-1);
    for(let k=0;k<8;k++) controller.chooseFlank(16500+k*100,{x:-1,y:0},{x:3,y:.08*sign},true);
    assert.equal(Math.sign(controller.referenceSettings().desiredBearingDeg),sign);
  });
}

for (const mode of ['left','right']) {
  test('short range current compensation using only UWB and IMU, '+mode,()=>{
    const ctl=new UwbSideFollowController({bearing_sign:1,bearing_scale:1,bearing_offset_deg:0,
      side_receiver_fov_half_deg:180, safety_distance_m:.3, uwb_timeout_ms:450,relative_steering_limit_deg:18});
    ctl.setMode(mode,1,90,30);
    const side=mode==='left'?1:-1;
    let output, telemetry, powered=false;
    for(let k=0;k<=36;k++){
      const now=40000+100*k;
      const x=(k-18)*.042;
      const y=side*(1+.04*Math.cos(.15*k));
      telemetry={armed:true,flightMode:'MANUAL',pilotSteering:{ready:true,type:3},positionSource:'uwb',
        attitude:{yaw:0,yawRateDegS:0,updatedAt:now},
        imuAcceleration:{northMps2:.04*Math.sin(.17*k),eastMps2:0,updatedAt:now},
        uwb:{online:true,fresh:true,distanceM:Math.hypot(x,y),azimuthDeg:Math.atan2(y,x)*180/Math.PI,
          measurementUpdatedAt:now-20,zoneAt:now-65,zoneSamples:9,measurementStatus:'trusted',
          activeReceiverIds:[1],sensors:[{receiverId:1,tagId:42,valid:true}]}};
      if(k===27||k===28)continue;
      output=ctl.update({now,connected:true,telemetry});
      assert.ok(output.safe && !output.gpsSpeedControlActive);
      assert.ok(Number.isFinite(output.steeringDegrees) && output.throttlePercent>=0);
      if(output.throttlePercent>0)powered=true;
      ctl.trackApplied(output.throttlePercent,output.steeringDegrees);
    }
    assert.ok(powered);
    const now=44100;
    telemetry.attitude.updatedAt=now;
    const stale=ctl.update({now,connected:true,telemetry});
    assert.equal(stale.throttlePercent,0);
    assert.equal(stale.steeringDegrees,0);
    assert.notEqual(stale.reason,'side_tracking');
    telemetry.uwb={...telemetry.uwb,measurementUpdatedAt:now,zoneAt:now,distanceM:.22};
    const close=ctl.update({now,connected:true,telemetry});
    assert.equal(close.throttlePercent,0);
    assert.equal(close.steeringDegrees,0);
  });
}

for (const mode of ['left','right']) {
  test('reacquire the nearer side on a sustained drift across the track, '+mode,()=>{
    const make=(distance)=>{
      const ctl=new UwbSideFollowController({bearing_sign:1,bearing_scale:1,bearing_offset_deg:0,
        side_receiver_fov_half_deg:180,safety_distance_m:.3,uwb_timeout_ms:450});
      ctl.setMode(mode,distance,90,30);
      ctl.flankCourse=0;
      ctl.flankChangedAt=30000;
      return ctl;
    };
    const sign=mode==='left'?1:-1;
    const flank=ctl=>Math.sign(ctl.referenceSettings().desiredBearingDeg);
    for(const distance of [1,2]){
      const ctl=make(distance);
      const cross=(t,y,ok=true)=>ctl.chooseFlank(t,{x:.75,y:0},{x:.15,y:-sign*y},ok);
      for(let k=0;k<7;k++)cross(33600+k*100,1.06);
      for(let k=0;k<8;k++)cross(34500+k*100,.68);
      for(let k=0;k<8;k++)cross(35500+k*100,.86,false);
      cross(36600,1.01);
      cross(36700,.97);
      cross(36800,1);
      assert.equal(flank(ctl),sign);
      cross(36900,1.03);
      assert.equal(flank(ctl),distance===1?-sign:sign);
      for(let k=0;k<11;k++)cross(37000+k*100,-.97);
      assert.equal(flank(ctl),distance===1?-sign:sign);
    }
  });
}
