import assert from 'node:assert/strict';
import test from 'node:test';
import { UwbSideMotion } from '../backend/uwb_side_motion.js';
import { UwbSideFollowController } from '../backend/uwb_side_follow_jetson.js';
import { calibratedSideDemand } from '../backend/uwb_relative_imu.js';

test('separates independent own-vessel and target acceleration along both axes', () => {
  const motion = new UwbSideMotion();
  const ownAcceleration = { x: 0.45, y: -0.25 };
  const acceleration = { x: -0.20, y: 0.18 };
  const initialVelocity = { x: 0.3, y: 0.05 };
  for (let i = 0; i < 24; i += 1) {
    const elapsed = i * 0.1;
    const position = {
      x: 0.5 + initialVelocity.x * elapsed + (acceleration.x - ownAcceleration.x) * elapsed ** 2 / 2,
      y: -2 + initialVelocity.y * elapsed + (acceleration.y - ownAcceleration.y) * elapsed ** 2 / 2,
    };
    motion.observe({ at: 1000 + i * 100, position, initialVelocity, ownAcceleration, uncertaintyM: 0.10 });
  }
  const estimate = motion.estimate(3300, ownAcceleration);
  assert.ok(Math.abs(estimate.targetAcceleration.x - acceleration.x) < 0.04, JSON.stringify(estimate));
  assert.ok(Math.abs(estimate.targetAcceleration.y - acceleration.y) < 0.04, JSON.stringify(estimate));
  assert.equal(motion.estimate(3300, null).targetAcceleration, null);
  motion.observe({ at: 3900, position: { x: 2, y: -2 }, initialVelocity, ownAcceleration, uncertaintyM: 0.10 });
  assert.equal(motion.estimate(3900, ownAcceleration), null, 'a radio gap clears the maneuver estimate');
});

test('side following keeps the physical left/right reference when the hull yaws and stops on a stale tag', () => {
  for (const [side, sign] of [['left', 1], ['right', -1]]) {
    const controller = new UwbSideFollowController({ side_receiver_fov_half_deg: 180, safety_distance_m: 0.3, bearing_sign: 1 });
    controller.setMode(side, 2);
    const now0 = 10000;
    let result;
    for (let i = 0; i < 34; i += 1) {
      const now = now0 + i * 100;
      const x = i * 0.032;
      const y = sign * 2;
      const yaw = i > 25 ? 12 : 0;
      const bearing = Math.atan2(y, x) * 180 / Math.PI - yaw;
      result = controller.update({ now, connected: true, telemetry: {
        attitude: { yaw, yawRateDegS: 0, updatedAt: now },
        imuAcceleration: { northMps2: 0, eastMps2: 0, updatedAt: now },
        armed: true, flightMode: 'MANUAL', pilotSteering: { ready: true, type: 0 },
        uwb: { online: true, fresh: true, distanceM: Math.hypot(x, y), azimuthDeg: bearing,
          measurementUpdatedAt: now, updatedAt: now, measurementStatus: 'trusted' },
      } });
    }
    assert.equal(result.reason, 'side_tracking');
    assert.ok(result.sideFormation.alongRelativeSpeedMps > 0.2);
    assert.ok(Math.abs(result.sideFormation.crossErrorM) < 0.2, JSON.stringify(result.sideFormation));
    assert.equal(result.absoluteSpeedObservable, false);
    assert.equal(result.targetVelocityNedMps, null);
    const stale = controller.update({ now: now0 + 4000, connected: true, telemetry: {
      attitude: { yaw: 12, yawRateDegS: 0, updatedAt: now0 + 4000 },
      armed: true, flightMode: 'MANUAL', pilotSteering: { ready: true, type: 0 },
      uwb: { online: true, fresh: false, distanceM: 2, azimuthDeg: 90 * sign,
        measurementUpdatedAt: now0 + 3300, updatedAt: now0 + 3300 },
    } });
    assert.equal(stale.throttlePercent, 0);
  }
});

test('a target on the opposite side is acquired from astern before the side tolerance can lock', () => {
  const controller = new UwbSideFollowController({ side_receiver_fov_half_deg: 180, safety_distance_m: 0.3, bearing_sign: 1 });
  controller.setMode('right', 2);
  let result;
  for (let i = 0; i < 30; i += 1) {
    const now = 20000 + i * 100;
    const x = 0.3 + i * 0.03;
    const y = 0.9;
    result = controller.update({ now, connected: true, telemetry: {
      attitude: { yaw: 0, yawRateDegS: 0, updatedAt: now },
      armed: true, flightMode: 'MANUAL', pilotSteering: { ready: true, type: 0 },
      uwb: { online: true, fresh: true, distanceM: Math.hypot(x, y),
        azimuthDeg: Math.atan2(y, x) * 180 / Math.PI, measurementUpdatedAt: now, updatedAt: now, measurementStatus: 'trusted' },
    } });
  }
  assert.equal(result.sideFormation.capturingSide, true);
  assert.equal(result.sideFormation.locked, false);
  assert.ok(Math.abs(result.positionErrorBodyM.y) < 0.01, 'no lateral crossing request before stern clearance');
});

test('fresh neutral motor feedback removes commanded thrust from the own-motion model', () => {
  const controller = new UwbSideFollowController();
  controller.relativeImuControl.throttle = 20;
  controller.stepS = 0.1;
  controller.updateOwnSurge(null, 0, null);
  const movingEstimate = controller.estimatedOwnSurgeMps;
  assert.ok(movingEstimate > 0);
  controller.updateOwnSurge(null, 0, 0);
  assert.ok(controller.estimatedOwnSurgeMps < movingEstimate);
  assert.ok(controller.estimatedOwnSurgeMps > 0, 'a neutral motor is not an instantaneous vessel stop');
});

test('a sustained slow turn recovers from course error rather than remaining gated indefinitely', () => {
  const controller = new UwbSideFollowController();
  controller.targetCourseDeg = 62.8;
  controller.stepS = 0.1;
  controller.neutralMotorTimeS = 1;
  const course = 120 * Math.PI / 180;
  const velocity = { x: 0.22 * Math.cos(course), y: 0.22 * Math.sin(course) };
  controller.updateTargetCourse(velocity, true, 1000);
  assert.equal(controller.targetCourseDeg, 62.8);
  for (let i = 1; i <= 36; i += 1) controller.updateTargetCourse(velocity, true, 1000 + 100 * i);
  assert.ok(controller.targetCourseDeg > 95, `course recovered only to ${controller.targetCourseDeg}`);
  controller.updateTargetCourse({ x: 0, y: 0 }, true, 4800);
  assert.ok(controller.targetCourseDeg > 95, 'a stopped target retains the last course');
});

test('an untrusted position interrupts confirmation of a large change of course', () => {
  const controller = new UwbSideFollowController();
  controller.targetCourseDeg = 63;
  controller.stepS = 0.1;
  const course = 120 * Math.PI / 180;
  const velocity = { x: 0.22 * Math.cos(course), y: 0.22 * Math.sin(course) };
  controller.updateTargetCourse(velocity, true, 1000);
  controller.updateTargetCourse(velocity, true, 1100);
  controller.neutral('side_measurement_untrusted');
  controller.updateTargetCourse(velocity, true, 1500);
  assert.equal(controller.targetCourseDeg, 63);
  assert.equal(controller.courseRateDegS, 0);
});

test('a stopped lead does not turn the formation when the hull speed estimate drifts', () => {
  const controller = new UwbSideFollowController();
  controller.targetCourseDeg = 120;
  controller.leadPaceMps = 0.04;
  controller.stepS = 0.1;
  controller.ownVelocityEstimate = { x: 0.29, y: 0.18 };
  for (let i = 0; i < 40; i += 1) {
    controller.updateTargetCourse({ x: -0.18, y: -0.06 }, true, 1000 + 100 * i);
  }
  assert.equal(controller.targetCourseDeg, 120);
  assert.equal(controller.courseRateDegS, 0);
});

test('calibrated PWM gain uses actual motor feedback and decays smoothly at neutral', () => {
  const controller = new UwbSideFollowController({ side_follow: { pwm_surge_gain_mps_per_percent: .04 } });
  controller.stepS = 0.1;
  controller.relativeImuControl.throttle = 28;
  for (let i = 0; i < 100; i += 1) controller.updateOwnSurge(null, 0, 12);
  assert.ok(Math.abs(controller.estimatedOwnSurgeMps - .48) < 0.01);
  controller.updateOwnSurge(null, 0, 0);
  assert.ok(controller.estimatedOwnSurgeMps < .48 && controller.estimatedOwnSurgeMps > .40);
});

function paceReference() {
  return {
    pace: { leadMps: 0.32, ownMps: 0.32, ownLateralMps: 0, speedPerPercent: 0.04 * 0.87, commandDeadband: 8 },
    courseVelocity: { x: 0, y: 0 }, courseErrorDeg: 0, alongAcceleration: 0,
    formationTurnRadS: 0, relativeBodyM: { x: 0, y: -2 }, relativeVelocityBodyMps: { x: 0, y: 0 },
    targetAcross: -2, distanceM: 2, uncertaintyM: 0.12,
  };
}

test('calibrated pace holds steady propulsion above deadband and commands neutral at a settled stop', () => {
  const ref = paceReference();
  const aligned = { x: 0, y: 0 };
  const travel = calibratedSideDemand(ref, aligned, 0.8, 1, 2, 0.3, 0.3);
  assert.equal(travel.demand, 0.32);
  assert.ok(Math.abs(travel.throttle - (8 + .32 / (.04 * .87))) < 1e-8);
  const stopped = calibratedSideDemand({ ...ref, pace: { ...ref.pace, leadMps: 0, ownMps: 0 } }, aligned, 0.8, 1, 2, 0.3, 0.3);
  assert.equal(stopped.throttle, 0);
});

test('the calibrated pace limits a close forward approach and accounts for turn radius', () => {
  const ref = paceReference();
  const aligned = { x: 0, y: 0 };
  const slowSide = calibratedSideDemand({ ...ref, formationTurnRadS: .05 }, aligned, 0.8, 1, 2, 0.3, 0.3);
  const fastSide = calibratedSideDemand({ ...ref, formationTurnRadS: -.05 }, aligned, 0.8, 1, 2, 0.3, 0.3);
  assert.ok(slowSide.demand < .32 && fastSide.demand > .32);
  const approach = calibratedSideDemand({ ...ref,
    relativeBodyM: { x: 1, y: 0.2 }, relativeVelocityBodyMps: { x: -.38, y: 0 },
    pace: { ...ref.pace, leadMps: .15 },
  }, { x: 0.4, y: 0 }, 0.8, 1, 1.02, 0.3, 0.3);
  assert.equal(approach.throttle, 0);
  assert.equal(calibratedSideDemand({ ...ref, pace: null }, aligned, 0.8, 1, 2, 0.3, 0.3), null);
});
