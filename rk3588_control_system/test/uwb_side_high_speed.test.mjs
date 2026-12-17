import { UwbSideFollowController } from '../backend/uwb_side_follow_jetson.js';
import test from 'node:test';
import assert from 'node:assert/strict';

function sample(side, {along=.12, across=1, closing=0, yaw=0, allow=true, d=1, pace=null, lead=1.85, own=1.75, course=0}={}) {
  const ctl = new UwbSideFollowController({
    relative_throttle_limit_percent:90, max_speed_mps:2, safety_distance_m:.3,
    commissioning_mode:false, relative_steering_limit_deg:18, max_yaw_rate_deg_s:14,
    steering_slew_deg_s:9, relative_throttle_accel_percent_s:30,
  });
  const position={x:along,y:side*across}, velocity={x:lead-own,y:-side*closing};
  const reference={
    allowFarCatchup:allow, useZone:true, coverageDeg:180, distanceM:d, bearingDeg:side*90,
    angleToleranceDeg:30, relativeBodyM:position,relativeVelocityBodyMps:velocity,
    zoneSurgeMps:own,zoneLead:{x:lead,y:0},coursePosition:position,courseVelocity:velocity,
    courseErrorDeg:course,maxSpeedMps:.8,positionGain:.4,uncertaintyM:.12,
    alongAcceleration:0,targetAlong:0,targetAcross:side*d,pace
  };
  return ctl.relativeImuControl.update({
    now:5000, reference, guidance:ctl.traditionalFastGuidance,
    preflight:{distanceM:Math.hypot(along,across),azimuthDeg:-side*90,yawDeg:0,measuredYawRateDegS:yaw},
    telemetry:{uwb:{measurementUpdatedAt:5000,directControl:true}},
  });
}
for(const side of [-1,1]) {
  test('confirmed high-speed beam match uses available drive, within the slew limit, side '+side,()=>{
    const x=sample(side);
    assert.equal(x.throttleLimitPercent,90);
    assert.equal(x.zone.throttle,90);
    assert.equal(x.zone.steer,0);
    assert.ok(x.throttlePercent>0 && x.throttlePercent<=3);
  });
  test('unwind when the hull is already turning toward the slot, side '+side,()=>{
    const offset={across:1.4,along:.6};
    assert.ok(side*sample(side,offset).zone.steer>0);
    assert.ok(side*sample(side,{...offset,yaw:8*side}).zone.steer<=0);
  });
  test('closing abeam cancels zone drive and the raw proximity stop still overrides, side '+side,()=>{
    const approaching=sample(side,{across:.84,closing:.2,along:0});
    assert.equal(approaching.zone.throttle,0);
    assert.equal(approaching.throttlePercent,0);
    const stop=sample(side,{across:.28,along:0});
    assert.equal(stop.reason,'holding_distance');
    assert.equal(stop.throttlePercent,0);
    assert.equal(stop.steeringDegrees,0);
  });
  test('no added authority during confirmation, wide course errors or long offsets, side '+side,()=>{
    assert.equal(sample(side,{allow:false}).throttleLimitPercent,36);
    assert.ok(sample(side,{course:80*side}).throttleLimitPercent<80);
    assert.equal(sample(side,{d:2,across:2}).throttleLimitPercent,80.28);
  });
}
