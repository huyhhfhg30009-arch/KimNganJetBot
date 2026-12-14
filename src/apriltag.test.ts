import test from 'node:test';
import assert from 'node:assert/strict';
import { Raycaster, Vector3 } from 'three';
import type { RobotPose } from './kinematics';
import {
  buildAprilTagMazeScene,
  MAZE_START_POSE,
} from './apriltagMazeScene';
import {
  APRILTAG_TABLE,
  AprilTagNavigator,
  TagState,
  senseVirtualCamera,
  senseLidar360,
  LIDAR_SAFETY_STOP_M,
} from './apriltagNavigator';
import {
  parseBotCode,
  BotCodeExecutor,
  CODE_PRESET_SQUARE,
  CODE_PRESET_STAR,
  CODE_PRESET_TRIANGLE,
} from './botCodeDrawer';

function makePose(x = 0, z = 0, heading = 0): RobotPose {
  return {
    x,
    z,
    heading,
    leftWheelAngle: 0,
    rightWheelAngle: 0,
    casterSwivelAngle: 0,
    casterRollAngle: 0,
    leftRpm: 0,
    rightRpm: 0,
    linearVelocity: 0,
    angularVelocity: 0,
  };
}

test('APRILTAG_TABLE matches exact apriltag_jetbot.py parameters for TAG 0..3', () => {
  assert.equal(APRILTAG_TABLE.length, 4);
  assert.deepEqual(
    APRILTAG_TABLE.map((w) => [
      w.tagId,
      w.direction,
      w.turnSpeedScan,
      w.approachTurnSpeed,
      w.forwardSpeed,
      w.desiredZM,
      w.stopTolerance,
      w.centerMargin,
      w.pauseAfter,
    ]),
    [
      [0, 'left', 0.06, 0.04, 0.2, 0.4, 0.05, 0.1, 0.8],
      [1, 'right', 0.06, 0.04, 0.2, 0.4, 0.05, 0.1, 0.8],
      [2, 'left', 0.06, 0.04, 0.2, 0.4, 0.05, 0.1, 0.8],
      [3, 'left', 0.06, 0.04, 0.15, 0.3, 0.04, 0.08, 0.0],
    ]
  );
});

test('Industrial artwork preserves the metric arena, solid sensor targets and draggable obstacles', () => {
  const maze = buildAprilTagMazeScene(1, false);
  maze.root.updateMatrixWorld(true);
  const ray = new Raycaster(new Vector3(-1.48, 0.15, 0), new Vector3(0, 0, 1));
  for (const targets of [maze.getLidarTargets(), maze.getOccluders()]) {
    const [hit] = ray.intersectObjects(targets, false);
    assert.equal(hit.object.name, 'maze_inner_wall');
    assert.ok(Math.abs(hit.distance - 1.35) < 1e-6);
  }
  assert.deepEqual(maze.clampInsideRedLine(2, 0), { x: 1.69, z: 0, hitRedLine: true });
  assert.equal(maze.getDraggables().length, 6);
  const obstacle = maze.addPhysicalObstacle(0.1, 0.4, 'box');
  assert.deepEqual([obstacle.width, obstacle.height, obstacle.depth], [0.26, 0.28, 0.26]);
  obstacle.mesh.position.set(0, obstacle.height / 2, 0.1);
  assert.ok(maze.resolveObstacleCollisions(0, 0).collided);
  maze.resetLayout();
  assert.equal(maze.getDraggables().length, 6);
  assert.deepEqual(maze.obstacles.map(({ x, z }) => [x, z]), [[-1.32, -1.28], [1.3, 1.28]]);
  maze.dispose();
});

test('AprilTag recognition at 0.80 m detects ID 0..3 with |z_m - 0.80| <= 0.10 m and rejects back-face / occlusion', () => {
  const maze = buildAprilTagMazeScene(1, false);
  const tagState = new TagState();

  for (const tagId of [0, 1, 2, 3]) {
    maze.resetLayout();
    const board = maze.tagBoards.find((b) => b.tagId === tagId)!;
    // Place board facing -Z at (0, 0.80 + 0.095) so camera at (0, 0.095) is exactly 0.80 m from tag face
    board.group.position.set(0, 0, 0.895);
    board.group.rotation.y = Math.PI;
    board.group.updateWorldMatrix(true, true);

    // Move other tags away behind robot so only target tag is in front
    for (const other of maze.tagBoards) {
      if (other.tagId !== tagId) {
        other.group.position.set(1.5, 0, -1.5);
        other.group.updateWorldMatrix(true, true);
      }
    }

    const pose = makePose(0, 0, 0);
    const res = senseVirtualCamera(pose, maze, tagState);
    assert.equal(tagState.seen, true, `TAG ${tagId} must be seen at 0.80 m`);
    assert.equal(tagState.tag_id, tagId, `Expected TAG ${tagId}`);
    assert.ok(
      Math.abs(tagState.z_m - 0.8) <= 0.1,
      `TAG ${tagId} z_m=${tagState.z_m} must be within ±0.10 m of 0.80 m`
    );
    assert.equal(res.roadStatus, 'Đường trống');

    // Rotate board 180 deg so camera looks at back of board -> must NOT detect
    board.group.rotation.y = 0;
    board.group.updateWorldMatrix(true, true);
    senseVirtualCamera(pose, maze, tagState);
    assert.equal(tagState.seen, false, `Back of TAG ${tagId} must not be detected`);

    // Restore front orientation and place physical obstacle directly between camera and tag -> LOS blocked
    board.group.rotation.y = Math.PI;
    board.group.updateWorldMatrix(true, true);
    maze.addPhysicalObstacle(0, 0.45, 'box');
    const occRes = senseVirtualCamera(pose, maze, tagState);
    assert.equal(
      tagState.seen,
      false,
      `Obstacle in front of TAG ${tagId} must block camera Line-of-Sight`
    );
    assert.equal(occRes.roadStatus, 'Vật cản');
  }

  maze.dispose();
});

test('RPLIDAR A1 at 0.40 m obstacle reports <= 0.10 m error and triggers safety stop <= 0.50 m', () => {
  const maze = buildAprilTagMazeScene(1, false);
  const tagState = new TagState();
  const pose = makePose(0, 0, 0);

  // Clear road first
  const clearCam = senseVirtualCamera(pose, maze, tagState);
  const clearLid = senseLidar360(pose, maze);
  assert.equal(clearCam.roadStatus, 'Đường trống');
  assert.equal(clearLid.obstacleStop, false);

  // Place 0.26 m deep box with center at z = 0.53 -> front face is exactly 0.40 m from robot center
  maze.addPhysicalObstacle(0, 0.53, 'box');
  const blockedCam = senseVirtualCamera(pose, maze, tagState);
  const blockedLid = senseLidar360(pose, maze);

  assert.ok(
    Math.abs(blockedLid.frontMinM - 0.4) <= 0.1,
    `LIDAR frontMinM=${blockedLid.frontMinM} must be within ±0.10 m of 0.40 m`
  );
  assert.equal(blockedLid.obstacleStop, true, `LIDAR must trigger stop <= ${LIDAR_SAFETY_STOP_M} m`);
  assert.equal(blockedCam.roadStatus, 'Vật cản');

  maze.dispose();
});

test('Autonomous AprilTagNavigator centers on all four tags in 3 runs without hitting obstacles or red lines', () => {
  const maze = buildAprilTagMazeScene(1, false);
  const nav = new AprilTagNavigator();
  let pose = makePose(MAZE_START_POSE.x, MAZE_START_POSE.z, MAZE_START_POSE.heading);
  assert.equal(pose.x, maze.tagBoards[0].defaultPos[0]);
  assert.equal(pose.heading, 0);

  nav.startRun(3);
  const dt = 0.04;
  let steps = 0;
  const maxSteps = 5000;

  while (nav.running && steps < maxSteps) {
    const completedBefore = nav.completedTagsInRun;
    const res = nav.step(pose, maze, dt);
    pose = res.pose;
    if (nav.completedTagsInRun > completedBefore) {
      const board = maze.tagBoards[nav.targetTagIndex];
      const heading = board.defaultRotY + Math.PI;
      const yawError = Math.atan2(Math.sin(pose.heading - heading), Math.cos(pose.heading - heading));
      const lateralError = (pose.x - board.defaultPos[0]) * Math.cos(heading) -
        (pose.z - board.defaultPos[1]) * Math.sin(heading);
      const tag = nav.lastCameraResult.visibleTags.find(tag => tag.tagId === board.tagId)!;
      const expectedDistance = APRILTAG_TABLE[nav.targetTagIndex].desiredZM;
      assert.ok(Math.abs(yawError) <= Math.PI / 90, `TAG ${board.tagId} yaw: ${yawError}`);
      assert.ok(Math.abs(lateralError) <= 0.02, `TAG ${board.tagId} lateral error: ${lateralError}`);
      assert.ok(Math.abs(tag.zM - expectedDistance) < 0.023, `TAG ${board.tagId} distance: ${tag.zM}`);
    }
    if (res.resetToStart) {
      assert.deepEqual({ x: pose.x, z: pose.z, heading: pose.heading }, MAZE_START_POSE);
    }
    steps++;
  }

  const st = nav.getStatus();
  assert.equal(st.phase, 'DONE', `Expected DONE, got ${st.phase} (${st.statusMessage})`);
  assert.equal(st.runHistory.length, 3, 'Must complete all 3 consecutive runs');

  for (const run of st.runHistory) {
    assert.equal(run.completedTags, 4, `Run ${run.runIndex} must reach 4/4 tags`);
    assert.equal(run.collisions, 0, `Run ${run.runIndex} must have 0 collisions`);
    assert.equal(run.redLineCrossings, 0, `Run ${run.runIndex} must have 0 red-line crossings`);
    assert.equal(run.success, true);
  }

  maze.dispose();
});

test('Dragging TAG 0 mid-approach triggers lost-tag recovery back to SCAN and still reaches TAG 0', () => {
  const maze = buildAprilTagMazeScene(1, false);
  const nav = new AprilTagNavigator();
  let pose = makePose(MAZE_START_POSE.x, MAZE_START_POSE.z, MAZE_START_POSE.heading);
  nav.startRun(1);

  const dt = 0.04;
  let dragged = false;

  for (let i = 0; i < 1200; i++) {
    const res = nav.step(pose, maze, dt);
    pose = res.pose;

    if (!dragged && nav.phase === 'APPROACH' && nav.targetTagIndex === 0) {
      // Drag TAG 0 far to the left so camera loses sight immediately
      const tag0 = maze.tagBoards.find((b) => b.tagId === 0)!;
      tag0.group.position.set(1.05, 0, 1.15);
      tag0.group.rotation.y = -Math.PI * 0.72;
      tag0.group.updateWorldMatrix(true, true);
      dragged = true;
    }

    if (nav.completedTagsInRun >= 1) break;
  }

  assert.equal(dragged, true, 'Robot must have entered APPROACH on TAG 0 before drag');
  assert.ok(
    nav.lostTagRecoveries >= 1,
    `Expected lostTagRecoveries >= 1 after dragging TAG 0, got ${nav.lostTagRecoveries}`
  );
  assert.ok(
    nav.completedTagsInRun >= 1,
    'Robot must reacquire dragged TAG 0 via SCAN and complete waypoint'
  );

  maze.dispose();
});

test('Placing obstacle directly in front of TAG 0 during approach blocks LOS and triggers LIDAR safety stop without colliding', () => {
  const maze = buildAprilTagMazeScene(1, false);
  const nav = new AprilTagNavigator();
  let pose = makePose(MAZE_START_POSE.x, MAZE_START_POSE.z, MAZE_START_POSE.heading);
  nav.startRun(1);

  const dt = 0.04;
  let placedObstacle = false;
  let observedStop = false;

  for (let i = 0; i < 400; i++) {
    const res = nav.step(pose, maze, dt);
    pose = res.pose;

    if (!placedObstacle && nav.phase === 'APPROACH' && nav.targetTagIndex === 0) {
      // Place crate 0.36 m directly in front of JetBot (blocking both TAG 0 LOS and LIDAR <= 0.50 m)
      const ox = pose.x + Math.sin(pose.heading) * 0.48;
      const oz = pose.z + Math.cos(pose.heading) * 0.48;
      maze.addPhysicalObstacle(ox, oz, 'box');
      placedObstacle = true;
    }

    if (placedObstacle && nav.phase === 'OBSTACLE_STOP') {
      observedStop = true;
      assert.equal(nav.tagState.seen, false, 'Camera must not see through blocking obstacle');
      assert.equal(nav.lastLidarResult.obstacleStop, true);
      break;
    }
  }

  assert.equal(placedObstacle, true);
  assert.equal(observedStop, true, 'Navigator must enter OBSTACLE_STOP on <= 0.50 m obstacle');
  assert.equal(nav.collisionsInRun, 0, 'Bot must not collide with obstacle');

  maze.dispose();
});

test('Safe BotCodeDrawer parser handles square/triangle presets, Vietnamese aliases, and syntax errors without eval', () => {
  const sq = parseBotCode(CODE_PRESET_SQUARE);
  assert.equal(sq.ok, true);
  assert.equal(sq.commands.filter((c) => c.type === 'move').length, 4);
  assert.equal(sq.commands.filter((c) => c.type === 'turn').length, 4);

  const tri = parseBotCode(CODE_PRESET_TRIANGLE);
  assert.equal(tri.ok, true);
  assert.equal(tri.commands.filter((c) => c.type === 'move').length, 3);
  assert.equal(tri.commands.filter((c) => c.type === 'turn').length, 3);

  const vn = parseBotCode('hinh_vuong(0.5)\nhinh_tam_giac(0.6)\ntien(0.2)\ntrai(45)');
  assert.equal(vn.ok, true);

  const bad = parseBotCode('forward(0.5)\ninvalid_cmd(10)');
  assert.equal(bad.ok, false);
  assert.equal(bad.errorLine, 2);
});

test('JetBot parser accepts custom drawing commands and reports invalid arguments by line', () => {
  const rectangle = parseBotCode('clear(); pen_down(); repeat(2) { forward(0.6); right(90); forward(0.3); right(90) }');
  assert.equal(rectangle.ok, true);
  assert.deepEqual(rectangle.commands.flatMap(c => c.type === 'move' ? [c.distanceM] : []), [0.6, 0.3, 0.6, 0.3]);

  const arc = parseBotCode('pen_up(); arc(0.4, -90); pen_down()');
  assert.equal(arc.ok, true);
  assert.equal(arc.commands.filter(c => c.type === 'pen').length, 2);
  assert.equal(arc.commands.reduce((sum, c) => c.type === 'turn' ? sum + c.angleDeg : sum, 0), -90);

  for (const source of ['polygon(2, 0.4)', 'circle(0)', 'arc(0.4, 0)', 'arc(0.4, 90, 1)', 'color("#1234")']) {
    const invalid = parseBotCode(`clear()\n${source}`);
    assert.equal(invalid.ok, false, source);
    assert.equal(invalid.errorLine, 2);
    assert.deepEqual(invalid.commands, []);
  }
  assert.equal(parseBotCode('repeat(1) { '.repeat(17) + 'clear()' + ' }'.repeat(17)).ok, false);
});

test('BotCodeExecutor closes preset and custom shapes and draws floor strokes in modes 03 and 05', () => {
  const maze = buildAprilTagMazeScene(1, false);

  for (const mode of ['simulator', 'apriltag'] as const) {
    for (const [label, code, expectedLength] of [
      ['square', CODE_PRESET_SQUARE, 3.2],
      ['triangle', CODE_PRESET_TRIANGLE, 2.4],
      ['star', CODE_PRESET_STAR, 4.25],
      ['hexagon', 'polygon(6, 0.35)', 2.1],
      ['circle', 'circle(0.4)', 2 * Math.PI * 0.4],
    ] as const) {
      const parsed = parseBotCode(code);
      assert.equal(parsed.ok, true);

      const executor = new BotCodeExecutor();
      let pose = makePose(0, 0, 0);
      executor.start(parsed.commands, pose, mode);

      const dt = 0.04;
      for (let i = 0; i < 600 && executor.running; i++) {
        pose = executor.step({
          mode,
          pose,
          dt,
          simulatorObstacles: [],
          simulatorUnitsPerMeter: 3.5,
          maze: mode === 'apriltag' ? maze : undefined,
          frontLidarDistM: 2.5,
        });
      }

      const st = executor.getStatus();
      const stats = executor.trail.getStats();
      assert.equal(st.finished, true, `${mode} ${label} should finish cleanly`);
      assert.ok(stats.strokeCount >= 1, `${mode} ${label} must create floor trail stroke`);
      assert.ok(stats.totalPoints >= 25, `${mode} ${label} must draw continuous vertices`);

      const unitScale = mode === 'apriltag' ? 1.0 : 3.5;
      const expectedPerim = expectedLength * unitScale;
      assert.ok(
        Math.abs(stats.totalLengthUnits - expectedPerim) <= 0.12 * unitScale,
        `${mode} ${label} trail length=${stats.totalLengthUnits} should match perimeter ${expectedPerim}`
      );

      // Bot should return close to origin after closed square/triangle
      const distBackToStart = Math.hypot(pose.x, pose.z);
      assert.ok(
        distBackToStart <= 0.1 * unitScale,
        `${mode} ${label} should close shape near start (err=${distBackToStart})`
      );

      executor.trail.dispose();
    }
  }

  maze.dispose();
});
