import { JETBOT } from './jetbotDimensions';
import * as THREE from 'three';
import type { RobotPose } from './kinematics';
import {
  TAG_SIZE_M,
  MAZE_START_POSE,
  type AprilTagMazeSceneHandles,
} from './apriltagMazeScene';

/**
 * Calibrated virtual CSI IMX219 camera intrinsics matching apriltag_jetbot.py.
 */
export const CAMERA_INTRINSICS = {
  width: 640,
  height: 480,
  fx: 620,
  fy: 620,
  cx: 320,
  cy: 240,
} as const;

export const LIDAR_SAFETY_STOP_M = 0.5;
export const LIDAR_FRONT_HALF_ANGLE_RAD = THREE.MathUtils.degToRad(32);
export const CAMERA_OBSTACLE_THRESHOLD_M = 0.65;

// Calibrated physical JetBot geometry at 1 unit = 1.00 m
const WHEEL_RADIUS_M = 0.033;
const TRACK_WIDTH_M = 0.195;
const CAMERA_FORWARD_OFFSET_M = (JETBOT.width / 2 - 0.024) / 10;
const DOCK_LATERAL_TOLERANCE_M = 0.02;
const DOCK_HEADING_TOLERANCE_RAD = THREE.MathUtils.degToRad(2);

// Conversion from apriltag_jetbot.py normalized motor commands to physical velocities
// turn 0.06 -> ~1.08 rad/s (smooth scan); approach_turn 0.04 -> ~0.72 rad/s;
// forward 0.20 -> ~0.44 m/s; forward 0.15 -> ~0.33 m/s
const FORWARD_SPEED_TO_MPS = 2.2;
const TURN_SPEED_TO_RADPS = 18.0;

export interface AprilTagWaypoint {
  tagId: number;
  label: string;
  direction: 'left' | 'right';
  turnSpeedScan: number;
  approachTurnSpeed: number;
  forwardSpeed: number;
  desiredZM: number;
  stopTolerance: number;
  centerMargin: number;
  pauseAfter: number;
}

/**
 * Exact 4-tag maze sequence & parameters from apriltag_jetbot.py APRILTAG_TABLE.
 */
export const APRILTAG_TABLE: readonly AprilTagWaypoint[] = [
  {
    tagId: 0,
    label: 'WP 1 — Bắt đầu',
    direction: 'left',
    turnSpeedScan: 0.06,
    approachTurnSpeed: 0.04,
    forwardSpeed: 0.2,
    desiredZM: 0.4,
    stopTolerance: 0.05,
    centerMargin: 0.1,
    pauseAfter: 0.8,
  },
  {
    tagId: 1,
    label: 'WP 2 — Phải',
    direction: 'right',
    turnSpeedScan: 0.06,
    approachTurnSpeed: 0.04,
    forwardSpeed: 0.2,
    desiredZM: 0.4,
    stopTolerance: 0.05,
    centerMargin: 0.1,
    pauseAfter: 0.8,
  },
  {
    tagId: 2,
    label: 'WP 3 — Dưới giữa',
    direction: 'left',
    turnSpeedScan: 0.06,
    approachTurnSpeed: 0.04,
    forwardSpeed: 0.2,
    desiredZM: 0.4,
    stopTolerance: 0.05,
    centerMargin: 0.1,
    pauseAfter: 0.8,
  },
  {
    tagId: 3,
    label: 'WP 4 — ĐÍCH',
    direction: 'left',
    turnSpeedScan: 0.06,
    approachTurnSpeed: 0.04,
    forwardSpeed: 0.15,
    desiredZM: 0.3,
    stopTolerance: 0.04,
    centerMargin: 0.08,
    pauseAfter: 0.0,
  },
] as const;

/**
 * Shared thread-safe-style TagState matching apriltag_jetbot.py.
 */
export class TagState {
  seen = false;
  tag_id: number | null = null;
  center_x = 0;
  center_y = 0;
  x_m = 0;
  y_m = 0;
  z_m = 0;
  areaPx = 0;
  projectedCorners: Array<[number, number]> = [];
  timestampMs = 0;

  update(
    tagId: number,
    centerX: number,
    centerY: number,
    xM: number,
    yM: number,
    zM: number,
    areaPx: number,
    projectedCorners: Array<[number, number]>
  ): void {
    this.seen = true;
    this.tag_id = tagId;
    this.center_x = centerX;
    this.center_y = centerY;
    this.x_m = xM;
    this.y_m = yM;
    this.z_m = zM;
    this.areaPx = areaPx;
    this.projectedCorners = projectedCorners;
    this.timestampMs = Date.now();
  }

  clear(): void {
    this.seen = false;
    this.tag_id = null;
    this.center_x = 0;
    this.center_y = 0;
    this.x_m = 0;
    this.y_m = 0;
    this.z_m = 0;
    this.areaPx = 0;
    this.projectedCorners = [];
  }
}

export interface DetectedTagSample {
  tagId: number;
  centerX: number;
  centerY: number;
  xM: number;
  yM: number;
  zM: number;
  worldX: number;
  worldZ: number;
  normalHeading: number;
  areaPx: number;
  corners: Array<[number, number]>;
}

export interface CameraSensingResult {
  primaryTag: DetectedTagSample | null;
  visibleTags: DetectedTagSample[];
  roadStatus: 'Đường trống' | 'Vật cản';
  obstacleDistM: number;
}

export interface LidarSensingResult {
  rayCount: number;
  distances: Float32Array;
  frontMinM: number;
  leftClearanceM: number;
  rightClearanceM: number;
  minAllM: number;
  obstacleStop: boolean;
}

export type NavigatorPhase =
  | 'IDLE'
  | 'SCAN'
  | 'PAUSE_AFTER_SCAN'
  | 'APPROACH'
  | 'OBSTACLE_STOP'
  | 'PAUSE_BETWEEN'
  | 'DONE'
  | 'FAILED';

export interface MazeRunRecord {
  runIndex: number;
  completedTags: number;
  totalTags: number;
  durationSec: number;
  collisions: number;
  redLineCrossings: number;
  success: boolean;
}

export interface MazeMotorCommand {
  forwardCmd: number; // in apriltag_jetbot.py scale (-0.20..0.20)
  turnCmd: number; // + = left, - = right (0.06 scan, 0.04 approach)
}

export interface NavigatorStatusSnapshot {
  running: boolean;
  phase: NavigatorPhase;
  targetTagIndex: number;
  targetTagId: number;
  targetLabel: string;
  currentRun: number;
  totalRuns: number;
  completedTagsInRun: number;
  collisionsInRun: number;
  redLineCrossingsInRun: number;
  obstacleStop: boolean;
  lostTagRecoveries: number;
  commandForward: number;
  commandTurn: number;
  statusMessage: string;
  runHistory: MazeRunRecord[];
}

// Pre-allocated scratch vectors for zero-GC sensing
const _camPos = new THREE.Vector3();
const _fwd = new THREE.Vector3();
const _right = new THREE.Vector3();
const _tagCenter = new THREE.Vector3();
const _tagQuat = new THREE.Quaternion();
const _tagNormal = new THREE.Vector3();
const _toCam = new THREE.Vector3();
const _rel = new THREE.Vector3();
const _cornerWorld = new THREE.Vector3();
const _rayDir = new THREE.Vector3();
const _lidarOrigin = new THREE.Vector3();

const _sharedRaycaster = new THREE.Raycaster();

/**
 * Computes virtual CSI camera world position from robot pose at 1:1 meter scale.
 */
export function getCameraWorldPositionFromPose(
  pose: RobotPose,
  out = new THREE.Vector3()
): THREE.Vector3 {
  const camHeightM = JETBOT.cameraAxis / 10;
  out.set(
    pose.x + Math.sin(pose.heading) * CAMERA_FORWARD_OFFSET_M,
    camHeightM,
    pose.z + Math.cos(pose.heading) * CAMERA_FORWARD_OFFSET_M
  );
  return out;
}

/**
 * Computes virtual RPLIDAR A1 turret world position from robot pose at 1:1 meter scale.
 */
export function getLidarWorldPositionFromPose(
  pose: RobotPose,
  out = new THREE.Vector3()
): THREE.Vector3 {
  const offset = JETBOT.lidarCenterZ / 10;
  out.set(pose.x + Math.sin(pose.heading) * offset, JETBOT.lidarAxis / 10,
    pose.z + Math.cos(pose.heading) * offset);
  return out;
}

/**
 * Performs physically grounded virtual CSI camera AprilTag recognition (FOV + front-face + 5-ray Line-of-Sight)
 * and binary road/obstacle classification ('Đường trống' vs 'Vật cản').
 */
export function senseVirtualCamera(
  pose: RobotPose,
  maze: AprilTagMazeSceneHandles,
  tagState: TagState,
  explicitCamPos?: THREE.Vector3
): CameraSensingResult {
  if (explicitCamPos) {
    _camPos.copy(explicitCamPos);
  } else {
    getCameraWorldPositionFromPose(pose, _camPos);
  }

  const sinH = Math.sin(pose.heading);
  const cosH = Math.cos(pose.heading);
  _fwd.set(sinH, 0, cosH);
  // fwd × (0,1,0) = (-cosH, 0, sinH)
  _right.set(-cosH, 0, sinH);

  const occluders = maze.getOccluders();
  for (const obj of occluders) {
    obj.updateMatrixWorld(true);
  }

  const visibleTags: DetectedTagSample[] = [];
  const halfTag = TAG_SIZE_M * 0.5;
  const cornerCheckHalf = TAG_SIZE_M * 0.42;
  const cornerOffsets: Array<[number, number]> = [
    [-halfTag, halfTag],
    [halfTag, halfTag],
    [halfTag, -halfTag],
    [-halfTag, -halfTag],
  ];

  for (const board of maze.tagBoards) {
    board.group.updateWorldMatrix(true, true);
    board.tagFaceMesh.getWorldPosition(_tagCenter);
    board.tagFaceMesh.getWorldQuaternion(_tagQuat);

    // 1. Front-face normal check (tag plane faces +Z locally)
    _tagNormal.set(0, 0, 1).applyQuaternion(_tagQuat).normalize();
    _toCam.subVectors(_camPos, _tagCenter);
    const distToCenter = _toCam.length();
    if (distToCenter < 0.08 || distToCenter > 4.8) continue;
    _toCam.divideScalar(distToCenter);

    // Reject if viewed from behind or extreme grazing angle
    if (_tagNormal.dot(_toCam) < 0.18) continue;

    // 2. Camera-space coordinates (matching OpenCV solvePnP: +Z forward, +X right, +Y down)
    _rel.subVectors(_tagCenter, _camPos);
    const zM = _rel.dot(_fwd);
    if (zM < 0.08 || zM > 4.6) continue;
    const xM = _rel.dot(_right);
    const yM = -_rel.y;

    const uCenter = (CAMERA_INTRINSICS.fx * xM) / zM + CAMERA_INTRINSICS.cx;
    const vCenter = (CAMERA_INTRINSICS.fy * yM) / zM + CAMERA_INTRINSICS.cy;

    // Reject if outside 640x480 camera FOV
    if (
      uCenter < 8 ||
      uCenter > CAMERA_INTRINSICS.width - 8 ||
      vCenter < 8 ||
      vCenter > CAMERA_INTRINSICS.height - 8
    ) {
      continue;
    }

    // 3. Line-of-Sight occlusion check (center + 4 corners against walls & obstacles)
    _rayDir.subVectors(_tagCenter, _camPos).normalize();
    _sharedRaycaster.set(_camPos, _rayDir);
    _sharedRaycaster.near = 0.02;
    _sharedRaycaster.far = distToCenter - 0.02;
    const centerHits = _sharedRaycaster.intersectObjects(occluders, false);
    if (centerHits.length > 0) continue;

    let unoccludedCorners = 0;
    const projectedCorners: Array<[number, number]> = [];

    for (const [lx, ly] of cornerOffsets) {
      // Slightly inset corner for raycast so edge touching board frame isn't false positive
      const checkX = (lx / halfTag) * cornerCheckHalf;
      const checkY = (ly / halfTag) * cornerCheckHalf;
      _cornerWorld
        .set(checkX, checkY, 0.002)
        .applyQuaternion(_tagQuat)
        .add(_tagCenter);

      const cDist = _cornerWorld.distanceTo(_camPos);
      _rayDir.subVectors(_cornerWorld, _camPos).divideScalar(cDist || 1);
      _sharedRaycaster.set(_camPos, _rayDir);
      _sharedRaycaster.near = 0.02;
      _sharedRaycaster.far = Math.max(0.03, cDist - 0.02);
      const cHits = _sharedRaycaster.intersectObjects(occluders, false);
      if (cHits.length === 0) unoccludedCorners++;

      // True outer corner projection for bounding box & contour area
      _cornerWorld
        .set(lx, ly, 0)
        .applyQuaternion(_tagQuat)
        .add(_tagCenter);
      _rel.subVectors(_cornerWorld, _camPos);
      const cz = Math.max(0.05, _rel.dot(_fwd));
      const cx = _rel.dot(_right);
      const cy = -_rel.y;
      const cu = (CAMERA_INTRINSICS.fx * cx) / cz + CAMERA_INTRINSICS.cx;
      const cv = (CAMERA_INTRINSICS.fy * cy) / cz + CAMERA_INTRINSICS.cy;
      projectedCorners.push([cu, cv]);
    }

    // Must see center + at least 3 corners cleanly (prevents peeking through obstacles)
    if (unoccludedCorners < 3) continue;

    // Shoelace polygon area in px^2 (matching cv2.contourArea)
    let area2 = 0;
    for (let i = 0; i < projectedCorners.length; i++) {
      const [x1, y1] = projectedCorners[i];
      const [x2, y2] = projectedCorners[(i + 1) % projectedCorners.length];
      area2 += x1 * y2 - x2 * y1;
    }
    const areaPx = Math.abs(area2) * 0.5;

    visibleTags.push({
      tagId: board.tagId,
      centerX: uCenter,
      centerY: vCenter,
      xM: Number(xM.toFixed(4)),
      yM: Number(yM.toFixed(4)),
      zM: Number(zM.toFixed(4)),
      worldX: _tagCenter.x,
      worldZ: _tagCenter.z,
      normalHeading: Math.atan2(_tagNormal.x, _tagNormal.z),
      areaPx,
      corners: projectedCorners,
    });
  }

  // Pick tag with maximum projected area (matching apriltag_jetbot.py max(contourArea))
  let primaryTag: DetectedTagSample | null = null;
  if (visibleTags.length > 0) {
    visibleTags.sort((a, b) => b.areaPx - a.areaPx);
    primaryTag = visibleTags[0];
    tagState.update(
      primaryTag.tagId,
      primaryTag.centerX,
      primaryTag.centerY,
      primaryTag.xM,
      primaryTag.yM,
      primaryTag.zM,
      primaryTag.areaPx,
      primaryTag.corners
    );
  } else {
    tagState.clear();
  }

  // 4. Camera forward obstacle vs free-road classifier ('Đường trống' vs 'Vật cản')
  let obstacleDistM = 4.5;
  const fanAnglesDeg = [-20, -12, -5, 0, 5, 12, 20];
  for (const deg of fanAnglesDeg) {
    const a = pose.heading + THREE.MathUtils.degToRad(deg);
    _rayDir.set(Math.sin(a), 0, Math.cos(a)).normalize();
    _sharedRaycaster.set(_camPos, _rayDir);
    _sharedRaycaster.near = 0.02;
    _sharedRaycaster.far = 4.5;
    const hits = _sharedRaycaster.intersectObjects(occluders, false);
    if (hits.length > 0 && hits[0].distance < obstacleDistM) {
      obstacleDistM = hits[0].distance;
    }
  }

  const roadStatus: 'Đường trống' | 'Vật cản' =
    obstacleDistM <= CAMERA_OBSTACLE_THRESHOLD_M ? 'Vật cản' : 'Đường trống';

  return {
    primaryTag,
    visibleTags,
    roadStatus,
    obstacleDistM: Number(obstacleDistM.toFixed(3)),
  };
}

function headingDifference(target: number, current: number): number {
  return THREE.MathUtils.euclideanModulo(target - current + Math.PI, 2 * Math.PI) - Math.PI;
}

function planTagApproach(
  pose: RobotPose,
  tag: DetectedTagSample,
  wp: AprilTagWaypoint,
  backingUp: boolean,
  cameraPosition?: THREE.Vector3
): { arrived: boolean; forwardCmd: number; turnCmd: number; backingUp: boolean } {
  const goalHeading = tag.normalHeading + Math.PI;
  const dx = tag.worldX - pose.x;
  const dz = tag.worldZ - pose.z;
  const lateralError = dx * Math.cos(goalHeading) - dz * Math.sin(goalHeading);
  const depth = dx * Math.sin(goalHeading) + dz * Math.cos(goalHeading);
  const cameraOffset = cameraPosition
    ? (cameraPosition.x - pose.x) * Math.sin(pose.heading) +
      (cameraPosition.z - pose.z) * Math.cos(pose.heading)
    : CAMERA_FORWARD_OFFSET_M;
  const remainingDepth = depth - wp.desiredZM - cameraOffset;
  const rangeTolerance = Math.min(wp.stopTolerance, 0.02);
  const centered = Math.abs(lateralError) <= Math.min(wp.centerMargin, DOCK_LATERAL_TOLERANCE_M);
  const atRange = Math.abs(remainingDepth) <= rangeTolerance;
  const aligned = Math.abs(headingDifference(goalHeading, pose.heading)) <= DOCK_HEADING_TOLERANCE_RAD;
  if (centered && atRange && aligned) {
    return { arrived: true, forwardCmd: 0, turnCmd: 0, backingUp: false };
  }

  // Steer towards a point on the tag's normal line, keeping the face in view.
  // Give a close, off-center approach room for a second pass before moving forward again.
  const reapproach = !centered && remainingDepth < (backingUp ? 0.21 : 0.045);
  const bearing = Math.atan2(dx, dz);
  const lookahead = Math.max(0.08, remainingDepth * 0.44);
  const steerToCenter = Math.atan2(lateralError, lookahead);
  const desiredHeading = goalHeading + (reapproach ? -steerToCenter : steerToCenter);
  const maxOffBearing = 0.31;
  const trackHeading = atRange && centered
    ? goalHeading
    : bearing + THREE.MathUtils.clamp(headingDifference(desiredHeading, bearing), -maxOffBearing, maxOffBearing);
  const turnError = headingDifference(trackHeading, pose.heading);
  const turnCmd = THREE.MathUtils.clamp(
    (4 * turnError) / TURN_SPEED_TO_RADPS,
    -wp.approachTurnSpeed,
    wp.approachTurnSpeed
  );

  let forwardCmd = 0;
  if (Math.abs(turnError) < 0.22 && !(atRange && centered)) {
    forwardCmd = THREE.MathUtils.clamp(
      reapproach ? -wp.forwardSpeed * 0.45 : (2.0 * remainingDepth) / FORWARD_SPEED_TO_MPS,
      -wp.forwardSpeed * 0.5,
      wp.forwardSpeed
    );
  }
  return { arrived: false, forwardCmd, turnCmd, backingUp: reapproach };
}

/**
 * Performs 360-degree RPLIDAR A1 raycast sensing in meters at 1:1 scale.
 * Reports exact obstacle distances and triggers obstacleStop when front cone <= 0.50 m.
 */
export function senseLidar360(
  pose: RobotPose,
  maze: AprilTagMazeSceneHandles,
  rayCount = 90,
  outDistances?: Float32Array,
  explicitLidarOrigin?: THREE.Vector3
): LidarSensingResult {
  const distances = outDistances ?? new Float32Array(rayCount);
  if (explicitLidarOrigin) {
    _lidarOrigin.copy(explicitLidarOrigin);
  } else {
    getLidarWorldPositionFromPose(pose, _lidarOrigin);
  }

  const targets = maze.getLidarTargets();
  for (const t of targets) {
    t.updateMatrixWorld(true);
  }

  const maxRangeM = 5.0;
  let frontMinM = maxRangeM;
  let minAllM = maxRangeM;
  let leftSum = 0;
  let leftCnt = 0;
  let rightSum = 0;
  let rightCnt = 0;

  for (let i = 0; i < rayCount; i++) {
    const localAngle = (i / rayCount) * Math.PI * 2;
    // Normalize signed angle in (-PI, PI] where 0 = straight ahead, + = left, - = right
    const signedAngle =
      localAngle > Math.PI ? localAngle - Math.PI * 2 : localAngle;
    const worldAngle = pose.heading + localAngle;
    _rayDir.set(Math.sin(worldAngle), 0, Math.cos(worldAngle)).normalize();

    _sharedRaycaster.set(_lidarOrigin, _rayDir);
    _sharedRaycaster.near = 0.02;
    _sharedRaycaster.far = maxRangeM;

    const hits = _sharedRaycaster.intersectObjects(targets, false);
    const dist = hits.length > 0 ? hits[0].distance : maxRangeM;
    distances[i] = dist;

    if (dist < minAllM) minAllM = dist;
    if (Math.abs(signedAngle) <= LIDAR_FRONT_HALF_ANGLE_RAD) {
      if (dist < frontMinM) frontMinM = dist;
    }
    if (signedAngle > 0.25 && signedAngle < 1.35) {
      leftSum += dist;
      leftCnt++;
    } else if (signedAngle < -0.25 && signedAngle > -1.35) {
      rightSum += dist;
      rightCnt++;
    }
  }

  return {
    rayCount,
    distances,
    frontMinM: Number(frontMinM.toFixed(3)),
    leftClearanceM: leftCnt > 0 ? leftSum / leftCnt : maxRangeM,
    rightClearanceM: rightCnt > 0 ? rightSum / rightCnt : maxRangeM,
    minAllM: Number(minAllM.toFixed(3)),
    obstacleStop: frontMinM <= LIDAR_SAFETY_STOP_M,
  };
}

/**
 * Steps JetBot differential-drive kinematics at exact 1 Three.js unit = 1.00 m scale for Mode 05,
 * enforcing red-line boundaries and physical obstacle collisions.
 */
export function stepMazePose(
  pose: RobotPose,
  linearVelocityMps: number,
  angularVelocityRadps: number,
  dt: number,
  maze: AprilTagMazeSceneHandles
): { pose: RobotPose; collided: boolean; hitRedLine: boolean } {
  const clampedDt = Math.min(Math.max(dt, 0), 0.1);
  const v = linearVelocityMps;
  const omega = angularVelocityRadps;

  const vLeft = v - (omega * TRACK_WIDTH_M) / 2;
  const vRight = v + (omega * TRACK_WIDTH_M) / 2;

  const leftOmega = vLeft / WHEEL_RADIUS_M;
  const rightOmega = vRight / WHEEL_RADIUS_M;

  const leftRpm = Math.round((leftOmega / (2 * Math.PI)) * 60);
  const rightRpm = Math.round((rightOmega / (2 * Math.PI)) * 60);

  const nextHeading = pose.heading + omega * clampedDt;
  const rawX = pose.x + Math.sin(nextHeading) * v * clampedDt;
  const rawZ = pose.z + Math.cos(nextHeading) * v * clampedDt;

  // Resolve obstacle collisions first, then red-line safety clamp
  const obsRes = maze.resolveObstacleCollisions(rawX, rawZ);
  const redRes = maze.clampInsideRedLine(obsRes.x, obsRes.z);

  let targetSwivel = pose.casterSwivelAngle;
  if (Math.abs(v) > 0.01 || Math.abs(omega) > 0.02) {
    targetSwivel = Math.atan2(-omega * 0.5, v >= 0 ? 1 : -1);
  }
  const swivelLerp = 1 - Math.exp(-10 * clampedDt);
  const casterSwivelAngle =
    pose.casterSwivelAngle +
    (targetSwivel - pose.casterSwivelAngle) * swivelLerp;

  return {
    collided: obsRes.collided,
    hitRedLine: redRes.hitRedLine,
    pose: {
      x: redRes.x,
      z: redRes.z,
      heading: nextHeading,
      leftWheelAngle: pose.leftWheelAngle + leftOmega * clampedDt,
      rightWheelAngle: pose.rightWheelAngle + rightOmega * clampedDt,
      casterSwivelAngle,
      casterRollAngle: pose.casterRollAngle + (v / 0.014) * clampedDt,
      leftRpm,
      rightRpm,
      linearVelocity: Number(v.toFixed(2)),
      angularVelocity: Number(omega.toFixed(2)),
    },
  };
}

/**
 * Autonomous AprilTag Maze Navigator implementing Navigator + MazeRunner from apriltag_jetbot.py
 * with dynamic lost-tag recovery, LIDAR <= 0.50 m safety stop, and 1-run / 3-run execution.
 */
export class AprilTagNavigator {
  public readonly tagState = new TagState();
  public phase: NavigatorPhase = 'IDLE';
  public running = false;
  public targetTagIndex = 0;
  public currentRun = 1;
  public totalRuns = 1;
  public completedTagsInRun = 0;
  public collisionsInRun = 0;
  public redLineCrossingsInRun = 0;
  public lostTagRecoveries = 0;
  public runHistory: MazeRunRecord[] = [];
  public statusMessage = 'Sẵn sàng';

  public lastCommand: MazeMotorCommand = { forwardCmd: 0, turnCmd: 0 };
  public lastCameraResult: CameraSensingResult = {
    primaryTag: null,
    visibleTags: [],
    roadStatus: 'Đường trống',
    obstacleDistM: 4.5,
  };
  public lastLidarResult: LidarSensingResult = {
    rayCount: 90,
    distances: new Float32Array(90).fill(5.0),
    frontMinM: 5.0,
    leftClearanceM: 5.0,
    rightClearanceM: 5.0,
    minAllM: 5.0,
    obstacleStop: false,
  };

  private phaseTimer = 0;
  private lostTagTimer = 0;
  private runElapsedSec = 0;
  private scanElapsedSec = 0;
  private obstacleStopTimer = 0;
  private nextRunPendingReset = false;
  private backingUpToAlign = false;

  public startRun(totalRuns: 1 | 3 = 1): void {
    this.totalRuns = totalRuns;
    this.currentRun = 1;
    this.runHistory = [];
    this.lostTagRecoveries = 0;
    this.beginSingleRun();
  }

  public stop(): void {
    this.running = false;
    this.phase = 'IDLE';
    this.lastCommand = { forwardCmd: 0, turnCmd: 0 };
    this.statusMessage = 'Đã dừng';
  }

  public consumePendingRunReset(): boolean {
    if (!this.nextRunPendingReset) return false;
    this.nextRunPendingReset = false;
    return true;
  }

  private beginSingleRun(): void {
    this.running = true;
    this.targetTagIndex = 0;
    this.completedTagsInRun = 0;
    this.collisionsInRun = 0;
    this.redLineCrossingsInRun = 0;
    this.runElapsedSec = 0;
    this.enterPhase('SCAN');
  }

  private enterPhase(next: NavigatorPhase): void {
    this.phase = next;
    this.phaseTimer = 0;
    this.lostTagTimer = 0;
    if (next === 'SCAN') {
      this.scanElapsedSec = 0;
      this.backingUpToAlign = false;
    }
    if (next === 'OBSTACLE_STOP') {
      this.obstacleStopTimer = 0;
    }
  }

  public getCurrentWaypoint(): AprilTagWaypoint {
    return APRILTAG_TABLE[
      Math.min(this.targetTagIndex, APRILTAG_TABLE.length - 1)
    ];
  }

  /**
   * Updates virtual camera and 360 LIDAR sensing without necessarily driving.
   */
  public updateSensors(
    pose: RobotPose,
    maze: AprilTagMazeSceneHandles,
    explicitCamPos?: THREE.Vector3,
    explicitLidarPos?: THREE.Vector3
  ): { camera: CameraSensingResult; lidar: LidarSensingResult } {
    this.lastCameraResult = senseVirtualCamera(
      pose,
      maze,
      this.tagState,
      explicitCamPos
    );
    this.lastLidarResult = senseLidar360(
      pose,
      maze,
      this.lastLidarResult.rayCount,
      this.lastLidarResult.distances,
      explicitLidarPos
    );
    return {
      camera: this.lastCameraResult,
      lidar: this.lastLidarResult,
    };
  }

  /**
   * Advances autonomous navigation by dt seconds, returning updated RobotPose.
   */
  public step(
    pose: RobotPose,
    maze: AprilTagMazeSceneHandles,
    dt: number,
    explicitCamPos?: THREE.Vector3,
    explicitLidarPos?: THREE.Vector3
  ): { pose: RobotPose; resetToStart: boolean } {
    const clampedDt = Math.min(Math.max(dt, 0), 0.05);
    this.updateSensors(pose, maze, explicitCamPos, explicitLidarPos);

    if (!this.running) {
      this.lastCommand = { forwardCmd: 0, turnCmd: 0 };
      return { pose, resetToStart: false };
    }

    this.runElapsedSec += clampedDt;
    this.phaseTimer += clampedDt;

    const wp = this.getCurrentWaypoint();
    let forwardCmd = 0;
    let turnCmd = 0;
    let resetToStart = false;

    const targetDetected = this.lastCameraResult.visibleTags.find(tag => tag.tagId === wp.tagId);

    if (this.phase === 'SCAN') {
      this.scanElapsedSec += clampedDt;
      if (targetDetected) {
        forwardCmd = 0;
        turnCmd = 0;
        this.statusMessage = `Đã thấy TAG ${wp.tagId} (${targetDetected.zM.toFixed(2)}m)`;
        this.enterPhase('PAUSE_AFTER_SCAN');
      } else {
        // Rotate in place at exact turnSpeedScan = 0.06
        turnCmd =
          wp.direction === 'left' ? wp.turnSpeedScan : -wp.turnSpeedScan;
        this.statusMessage = `Quét tìm TAG ${wp.tagId} (${wp.direction === 'left' ? 'trái' : 'phải'})`;
        if (this.scanElapsedSec > 25) {
          // Safety timeout if user completely buried tag behind walls
          this.statusMessage = `Đang tìm lại TAG ${wp.tagId} (bị che khuất)`;
        }
      }
    } else if (this.phase === 'PAUSE_AFTER_SCAN') {
      forwardCmd = 0;
      turnCmd = 0;
      if (this.phaseTimer >= 0.15) {
        this.enterPhase('APPROACH');
      }
    } else if (this.phase === 'OBSTACLE_STOP') {
      // Hold stopped immediately when LIDAR front <= 0.50 m
      forwardCmd = 0;
      turnCmd = 0;
      this.obstacleStopTimer += clampedDt;
      this.statusMessage = `Dừng an toàn LIDAR ${this.lastLidarResult.frontMinM.toFixed(2)}m ≤ 0.50m`;
      if (!this.lastLidarResult.obstacleStop && this.obstacleStopTimer >= 0.35) {
        this.enterPhase(targetDetected ? 'APPROACH' : 'SCAN');
      }
    } else if (this.phase === 'APPROACH') {
      // Highest-priority safety check #1: LIDAR <= 0.50 m stops forward motion immediately
      if (this.lastLidarResult.obstacleStop) {
        forwardCmd = 0;
        turnCmd = 0;
        this.enterPhase('OBSTACLE_STOP');
      } else if (!targetDetected) {
        // Dynamic lost-tag recovery (e.g., user dragged tag board or placed obstacle blocking LOS)
        forwardCmd = 0;
        turnCmd = 0;
        this.lostTagTimer += clampedDt;
        this.statusMessage = `Mất dấu TAG ${wp.tagId}, chờ tìm lại...`;
        if (this.lostTagTimer >= 0.4) {
          this.lostTagRecoveries++;
          this.statusMessage = `Quay lại SCAN tìm TAG ${wp.tagId}`;
          this.enterPhase('SCAN');
        }
      } else {
        this.lostTagTimer = 0;
        const approach = planTagApproach(pose, targetDetected, wp, this.backingUpToAlign, explicitCamPos);
        this.backingUpToAlign = approach.backingUp;
        if (approach.arrived) {
          this.completedTagsInRun++;
          this.statusMessage = `Đạt TAG ${wp.tagId} (z=${targetDetected.zM.toFixed(2)}m)`;
          this.enterPhase('PAUSE_BETWEEN');
        } else {
          forwardCmd = approach.forwardCmd;
          turnCmd = approach.turnCmd;
          this.statusMessage = forwardCmd < 0
            ? `Lùi chỉnh vị trí TAG ${wp.tagId}`
            : `Căn giữa TAG ${wp.tagId} (z=${targetDetected.zM.toFixed(2)}m)`;
          if (forwardCmd !== 0) {
            const lookahead = Math.sign(forwardCmd) * 0.14;
            const nextX = pose.x + Math.sin(pose.heading) * lookahead;
            const nextZ = pose.z + Math.cos(pose.heading) * lookahead;
            if (maze.isOutsideRedLine(nextX, nextZ, 0.02)) {
              forwardCmd = 0;
              this.statusMessage = 'Dừng chỉnh hướng: sát vạch đỏ';
            }
          }
        }
      }
    } else if (this.phase === 'PAUSE_BETWEEN') {
      forwardCmd = 0;
      turnCmd = 0;
      if (this.phaseTimer >= wp.pauseAfter) {
        if (this.targetTagIndex + 1 < APRILTAG_TABLE.length) {
          this.targetTagIndex++;
          this.enterPhase('SCAN');
        } else {
          // Completed all 4 tags for this run!
          this.runHistory.push({
            runIndex: this.currentRun,
            completedTags: this.completedTagsInRun,
            totalTags: APRILTAG_TABLE.length,
            durationSec: Number(this.runElapsedSec.toFixed(1)),
            collisions: this.collisionsInRun,
            redLineCrossings: this.redLineCrossingsInRun,
            success:
              this.completedTagsInRun === APRILTAG_TABLE.length &&
              this.collisionsInRun === 0 &&
              this.redLineCrossingsInRun === 0,
          });

          if (this.currentRun < this.totalRuns) {
            this.currentRun++;
            this.nextRunPendingReset = true;
            resetToStart = true;
            this.completedTagsInRun = 0;
            this.collisionsInRun = 0;
            this.redLineCrossingsInRun = 0;
            this.runElapsedSec = 0;
            this.targetTagIndex = 0;
            this.enterPhase('SCAN');
            this.statusMessage = `Hoàn tất lượt ${this.currentRun - 1}/${this.totalRuns} — Bắt đầu lượt ${this.currentRun}/${this.totalRuns}`;
          } else {
            this.running = false;
            this.enterPhase('DONE');
            this.statusMessage = `Hoàn thành ${this.totalRuns}/${this.totalRuns} lượt (4/4 tag)`;
          }
        }
      }
    }

    this.lastCommand = { forwardCmd, turnCmd };

    if (resetToStart) {
      const resetPose: RobotPose = {
        ...pose,
        x: MAZE_START_POSE.x,
        z: MAZE_START_POSE.z,
        heading: MAZE_START_POSE.heading,
        leftRpm: 0,
        rightRpm: 0,
        linearVelocity: 0,
        angularVelocity: 0,
      };
      return { pose: resetPose, resetToStart: true };
    }

    const vMps = forwardCmd * FORWARD_SPEED_TO_MPS;
    const omegaRadps = turnCmd * TURN_SPEED_TO_RADPS;
    const stepped = stepMazePose(pose, vMps, omegaRadps, clampedDt, maze);
    if (stepped.collided) this.collisionsInRun++;
    if (stepped.hitRedLine) this.redLineCrossingsInRun++;

    return { pose: stepped.pose, resetToStart: false };
  }

  public getStatus(): NavigatorStatusSnapshot {
    const wp = this.getCurrentWaypoint();
    return {
      running: this.running,
      phase: this.phase,
      targetTagIndex: this.targetTagIndex,
      targetTagId: wp.tagId,
      targetLabel: wp.label,
      currentRun: this.currentRun,
      totalRuns: this.totalRuns,
      completedTagsInRun: this.completedTagsInRun,
      collisionsInRun: this.collisionsInRun,
      redLineCrossingsInRun: this.redLineCrossingsInRun,
      obstacleStop: this.lastLidarResult.obstacleStop,
      lostTagRecoveries: this.lostTagRecoveries,
      commandForward: this.lastCommand.forwardCmd,
      commandTurn: this.lastCommand.turnCmd,
      statusMessage: this.statusMessage,
      runHistory: [...this.runHistory],
    };
  }
}
