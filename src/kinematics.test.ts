import test from 'node:test';
import assert from 'node:assert/strict';
import {
  stepDifferentialDrive,
  computeExplodedOffsets,
  computeAssemblyStepState,
  computeTelemetry,
  type RobotPose,
} from './kinematics';

const initialPose: RobotPose = {
  x: 0,
  z: 0,
  heading: 0,
  leftWheelAngle: 0,
  rightWheelAngle: 0,
  casterSwivelAngle: 0,
  casterRollAngle: 0,
  leftRpm: 0,
  rightRpm: 0,
  linearVelocity: 0,
  angularVelocity: 0,
};

test('stepDifferentialDrive moves forward along +Z when throttle > 0 and steering = 0', () => {
  const { pose, collided } = stepDifferentialDrive(
    initialPose,
    { throttle: 1, steering: 0 },
    0.05
  );
  assert.equal(collided, false);
  assert.ok(pose.z > 0, 'Expected z > 0 on forward throttle');
  assert.equal(pose.x, 0);
  assert.ok(pose.leftRpm > 0);
  assert.equal(pose.leftRpm, pose.rightRpm);
});

test('stepDifferentialDrive rotates in place when throttle = 0 and steering != 0', () => {
  const { pose } = stepDifferentialDrive(
    initialPose,
    { throttle: 0, steering: 1 },
    0.05
  );
  assert.ok(pose.heading < 0, 'Right steering rotates heading negatively');
  assert.equal(pose.leftRpm, -pose.rightRpm);
});

test('stepDifferentialDrive resolves obstacle collision and sets collided flag', () => {
  const { pose, collided } = stepDifferentialDrive(
    initialPose,
    { throttle: 1, steering: 0 },
    0.05,
    [{ id: 'box1', x: 0, z: 1.0, width: 1.0, depth: 1.0, height: 1.0, color: 0xff0000 }]
  );
  assert.equal(collided, true);
  assert.ok(pose.z < 0.5, 'Robot is pushed back from obstacle');
});

test('computeExplodedOffsets returns zero offsets at t=0 and separated offsets at t=1', () => {
  const zero = computeExplodedOffsets(0);
  assert.deepEqual(zero.rplidarAssy, [0, 0, 0]);
  assert.deepEqual(zero.leftWheel, [0, 0, 0]);

  const full = computeExplodedOffsets(1);
  assert.ok(full.rplidarAssy[1] > full.jetsonNano[1]);
  assert.ok(full.jetsonNano[1] > full.wavesharePcb[1]);
  assert.ok(full.wavesharePcb[1] > full.battery[1]);
  assert.ok(full.motors[1] < 0);
});

test('computeAssemblyStepState enables components progressively across 7 steps', () => {
  const step1 = computeAssemblyStepState(1);
  assert.equal(step1.motors, true);
  assert.equal(step1.wheels, false);
  assert.equal(step1.powerOn, false);

  const step4 = computeAssemblyStepState(4);
  assert.equal(step4.wheels, true);
  assert.equal(step4.jetsonNano, true);
  assert.equal(step4.cameraAssy, false);

  const step7 = computeAssemblyStepState(7);
  assert.equal(step7.rplidarAssy, true);
  assert.equal(step7.antennas, true);
  assert.equal(step7.powerOn, true);
});

test('computeTelemetry reflects 3S 18650 voltage up to 12.6V and power state', () => {
  const active = computeTelemetry(initialPose, true, true, 0);
  assert.equal(active.batteryVoltage, 12.6);
  assert.equal(active.batteryPercent, 100);
  assert.equal(active.lidarHz, 8000);
  assert.equal(active.rosStatus, 'SCANNING');

  const off = computeTelemetry(initialPose, true, false, 10);
  assert.equal(off.batteryVoltage, 0);
  assert.equal(off.rosStatus, 'STANDBY');
});
