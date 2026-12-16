import test from 'node:test';
import assert from 'node:assert/strict';
import {
  ARENA_WALL_CENTER,
  ARENA_WALL_THICKNESS,
  ArenaAutopilot,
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

test('perimeter stops the chassis before the wall and permits reversing', () => {
  const innerWall = ARENA_WALL_CENTER - ARENA_WALL_THICKNESS / 2;
  const start = { ...initialPose, z: innerWall - 1.2 };
  const forward = { throttle: 1, steering: 0, speedMultiplier: 2 };
  const contact = stepDifferentialDrive(start, forward, 0.1);
  assert.equal(contact.collided, true);
  assert.ok(contact.pose.z + 1.15 <= innerWall);
  assert.equal(stepDifferentialDrive(contact.pose, forward, 0.1).pose.linearVelocity, 0);
  const reverse = stepDifferentialDrive(contact.pose, { throttle: -1, steering: 0 }, 0.1);
  assert.equal(reverse.collided, false);
  assert.ok(reverse.pose.z < contact.pose.z);
});

test('autopilot pivots away and drives out of contact with a wall, a corner, or a box', () => {
  const limit = ARENA_WALL_CENTER - ARENA_WALL_THICKNESS / 2 - 1.15;
  const box = { id: 'box', x: 0, z: 2, width: 2, depth: 1, height: 1, color: 0 };
  const scenarios = [
    { start: { ...initialPose, z: limit }, obstacles: [] },
    { start: { ...initialPose, x: limit, z: limit, heading: Math.PI / 4 }, obstacles: [] },
    { start: { ...initialPose, z: 0.35 }, obstacles: [box] },
  ];
  for (const { start, obstacles } of scenarios) {
    const autopilot = new ArenaAutopilot();
    const dt = 0.05;
    assert.equal(autopilot.drive(start, obstacles, dt).throttle, 0);
    let pose = start;
    for (let frame = 0; frame < 90; frame++) {
      const result = stepDifferentialDrive(pose, autopilot.drive(pose, obstacles, dt), dt, obstacles);
      assert.equal(result.collided, false);
      pose = result.pose;
    }
    assert.ok(Math.hypot(pose.x - start.x, pose.z - start.z) > 4);
  }
});

test('autopilot returns inward into the arena instead of hugging perimeter walls', () => {
  const limit = ARENA_WALL_CENTER - ARENA_WALL_THICKNESS / 2 - 1.15;
  const autopilot = new ArenaAutopilot();
  const dt = 0.05;
  // Start near +Z wall heading parallel to the wall (+X)
  let pose: RobotPose = { ...initialPose, x: -4, z: limit - 0.8, heading: Math.PI / 2 };
  let interiorFrames = 0;
  for (let frame = 0; frame < 360; frame++) {
    const result = stepDifferentialDrive(pose, autopilot.drive(pose, [], dt), dt, []);
    assert.equal(result.collided, false);
    pose = result.pose;
    const wallMargin = Math.min(limit - Math.abs(pose.x), limit - Math.abs(pose.z));
    if (wallMargin > 4.5) interiorFrames++;
  }
  assert.ok(
    interiorFrames > 120,
    `Expected robot to explore interior instead of hugging wall, got only ${interiorFrames} interior frames`
  );
});

test('autopilot avoids an interior obstacle with a minimal turn instead of over-rotating', () => {
  const autopilot = new ArenaAutopilot();
  const dt = 0.05;
  const barrier = { id: 'b', x: 0, z: 6.8, width: 3.2, depth: 0.8, height: 1.4, color: 0 };
  let pose: RobotPose = { ...initialPose, x: 0, z: 2.5, heading: 0 };
  for (let frame = 0; frame < 40; frame++) {
    const res = stepDifferentialDrive(pose, autopilot.drive(pose, [barrier], dt), dt, [barrier]);
    assert.equal(res.collided, false);
    pose = res.pose;
  }
  const turnedDeg = Math.abs(Math.atan2(Math.sin(pose.heading), Math.cos(pose.heading))) * (180 / Math.PI);
  assert.ok(turnedDeg >= 20 && turnedDeg <= 75, `Expected modest turn (20..75 deg), got ${turnedDeg.toFixed(1)} deg`);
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
