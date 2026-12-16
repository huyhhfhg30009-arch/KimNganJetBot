export interface RobotPose {
  x: number;
  z: number;
  heading: number; // radians, 0 = +Z (forward)
  leftWheelAngle: number;
  rightWheelAngle: number;
  casterSwivelAngle: number;
  casterRollAngle: number;
  leftRpm: number;
  rightRpm: number;
  linearVelocity: number; // m/s
  angularVelocity: number; // rad/s
}

export interface ObstacleBox {
  id: string;
  x: number;
  z: number;
  width: number;
  depth: number;
  height: number;
  color: number;
}

export interface DriveInput {
  throttle: number; // -1 to 1 (forward/backward)
  steering: number; // -1 to 1 (left/right turn)
  speedMultiplier?: number; // 0.5 to 2.0
}

export interface ExplodedOffsets {
  chassis: [number, number, number];
  motors: [number, number, number];
  leftWheel: [number, number, number];
  rightWheel: [number, number, number];
  frontCaster: [number, number, number];
  rearCaster: [number, number, number];
  battery: [number, number, number];
  wavesharePcb: [number, number, number];
  antennas: [number, number, number];
  jetsonNano: [number, number, number];
  cameraAssy: [number, number, number];
  rplidarAssy: [number, number, number];
}

export interface AssemblyStepVisibility {
  step: number;
  chassis: boolean;
  motors: boolean;
  casters: boolean;
  smaConnectors: boolean;
  wheels: boolean;
  battery: boolean;
  wavesharePcb: boolean;
  jetsonNano: boolean;
  cameraAssy: boolean;
  rplidarAssy: boolean;
  antennas: boolean;
  powerOn: boolean;
}

export interface TelemetryData {
  batteryVoltage: number; // 9.6V to 12.6V
  batteryPercent: number; // 0 to 100
  cellVoltages: [number, number, number];
  currentDrawAmps: number;
  powerWatts: number;
  leftRpm: number;
  rightRpm: number;
  lidarHz: number;
  lidarAngleDeg: number;
  cpuTempC: number;
  gpuLoadPercent: number;
  ipAddress: string;
  rosStatus: 'ACTIVE' | 'STANDBY' | 'SCANNING';
}

const WHEEL_RADIUS = 0.33; // 33mm in scene units (1 unit = 100mm)
const TRACK_WIDTH = 1.95; // distance between left & right wheels in scene units
const ROBOT_COLLISION_RADIUS = 1.15;
export const ARENA_WALL_CENTER = 14.2;
export const ARENA_WALL_THICKNESS = 0.35;
const ARENA_CENTER_LIMIT = ARENA_WALL_CENTER - ARENA_WALL_THICKNESS / 2 - ROBOT_COLLISION_RADIUS;
const MAX_ANGULAR_SPEED = 2.6;

function clampToArena(value: number): number {
  return Math.max(-ARENA_CENTER_LIMIT, Math.min(value, ARENA_CENTER_LIMIT));
}

function wallMarginAt(x: number, z: number): number {
  return Math.min(ARENA_CENTER_LIMIT - Math.abs(x), ARENA_CENTER_LIMIT - Math.abs(z));
}

function normalizeAngle(angle: number): number {
  return Math.atan2(Math.sin(angle), Math.cos(angle));
}

function obstacleOffset(x: number, z: number, box: ObstacleBox): [number, number] {
  const dx = x - box.x;
  const dz = z - box.z;
  return [
    dx - Math.max(-box.width / 2, Math.min(dx, box.width / 2)),
    dz - Math.max(-box.depth / 2, Math.min(dz, box.depth / 2)),
  ];
}

function pathClearance(
  pose: RobotPose,
  heading: number,
  obstacles: ObstacleBox[],
  maxDist = 10
): number {
  const stepDist = 0.25;
  const maxSteps = Math.round(maxDist / stepDist);
  const stepX = Math.sin(heading) * stepDist;
  const stepZ = Math.cos(heading) * stepDist;
  for (let step = 1; step <= maxSteps; step++) {
    const x = pose.x + step * stepX;
    const z = pose.z + step * stepZ;
    if (clampToArena(x) !== x || clampToArena(z) !== z) return (step - 1) * stepDist;
    for (const obstacle of obstacles) {
      const [dx, dz] = obstacleOffset(x, z, obstacle);
      if (dx * dx + dz * dz < ROBOT_COLLISION_RADIUS ** 2 - 1e-8) return (step - 1) * stepDist;
    }
  }
  return maxDist;
}

export class ArenaAutopilot {
  private targetHeading: number | null = null;
  private decisionCount = 0;

  reset(): void {
    this.targetHeading = null;
    this.decisionCount = 0;
  }

  drive(pose: RobotPose, obstacles: ObstacleBox[], dt: number): DriveInput {
    if (this.targetHeading === null) {
      const aheadClearance = pathClearance(pose, pose.heading, obstacles, 10);
      const curMargin = wallMarginAt(pose.x, pose.z);
      const aheadX = pose.x + Math.sin(pose.heading) * 3.5;
      const aheadZ = pose.z + Math.cos(pose.heading) * 3.5;
      const aheadMargin = wallMarginAt(aheadX, aheadZ);
      const huggingWall =
        curMargin < 2.6 && aheadMargin < 2.8 && aheadMargin <= curMargin + 0.6;

      if (aheadClearance >= 2.6 && !huggingWall) {
        return { throttle: 0.72, steering: 0 };
      }

      const nearWall = curMargin < 3.4;
      const turnSignPref = this.decisionCount % 2 === 0 ? 1 : -1;

      // Score 36 candidate directions:
      // - In the interior: take the smallest clear turn around obstacles (avoid over-rotating).
      // - Near walls: turn cleanly inward (~100-135 deg) without hugging walls or doing 180 deg U-turns.
      let bestScore = -Infinity;
      let bestHeading: number | null = null;
      let fallbackClearance = -1;
      let fallbackHeading: number | null = null;

      for (let index = 1; index < 36; index++) {
        const turn = normalizeAngle((index * Math.PI) / 18);
        const absTurn = Math.abs(turn);
        const heading = pose.heading + turn;
        const clearance = pathClearance(pose, heading, obstacles, 10);
        if (clearance > fallbackClearance) {
          fallbackClearance = clearance;
          fallbackHeading = heading;
        }
        if (clearance < 2.6) continue;

        const probe = Math.min(clearance, 5.5);
        const px = pose.x + Math.sin(heading) * probe;
        const pz = pose.z + Math.cos(heading) * probe;
        const mx = pose.x + Math.sin(heading) * (probe * 0.5);
        const mz = pose.z + Math.cos(heading) * (probe * 0.5);
        const endMargin = wallMarginAt(px, pz);
        const midMargin = wallMarginAt(mx, mz);

        // Cap wall-margin reward once safely inside the arena (4.2u) so interior turns don't pull backward.
        let score =
          Math.min(clearance, 7.0) * 0.65 +
          Math.min(endMargin, 4.2) * 0.75 +
          Math.min(midMargin, 3.6) * 0.35;

        if (endMargin < 3.2) {
          score -= (3.2 - endMargin) * 2.5;
        }

        if (nearWall) {
          // Prefer natural diagonal inward turns over wall-hugging (<95 deg) or full U-turns (>140 deg).
          score -= absTurn * 0.45;
          if (absTurn > 2.45) {
            score -= (absTurn - 2.45) * 2.2;
          }
          if (Math.sign(turn) === turnSignPref) score += 0.35;
        } else {
          // Strongly prefer minimal turn angles to glide smoothly around obstacles.
          score -= absTurn * 1.35;
          if (Math.sign(turn) === turnSignPref) score += 0.18;
        }

        if (score > bestScore) {
          bestScore = score;
          bestHeading = heading;
        }
      }

      this.decisionCount++;
      if (bestHeading !== null) {
        this.targetHeading = bestHeading;
      } else if (fallbackHeading !== null && fallbackClearance >= 0.75) {
        this.targetHeading = fallbackHeading;
      } else {
        return { throttle: -0.4, steering: 0.35 };
      }
    }

    if (this.targetHeading === null) return { throttle: 0, steering: 0 };
    const remaining = normalizeAngle(this.targetHeading - pose.heading);
    if (Math.abs(remaining) < 0.01) {
      this.targetHeading = null;
      return { throttle: 0, steering: 0 };
    }
    const maxTurn = MAX_ANGULAR_SPEED * Math.max(dt, 0.0001);
    const steering = -Math.max(-1, Math.min(1, remaining / maxTurn));
    return { throttle: 0, steering };
  }
}

/**
 * Steps differential-drive kinematics for the NVIDIA JetBot with obstacle & boundary collision.
 */
export function stepDifferentialDrive(
  pose: RobotPose,
  input: DriveInput,
  dt: number,
  obstacles: ObstacleBox[] = []
): { pose: RobotPose; collided: boolean } {
  const clampedDt = Math.min(Math.max(dt, 0), 0.1);
  const mult = input.speedMultiplier ?? 1.0;
  const maxLinearSpeed = 3.2 * mult; // scene units / s
  const maxAngularSpeed = MAX_ANGULAR_SPEED * mult;

  const v = input.throttle * maxLinearSpeed;
  const omega = -input.steering * maxAngularSpeed;

  // Differential drive wheel surface velocities
  const vLeft = v - (omega * TRACK_WIDTH) / 2;
  const vRight = v + (omega * TRACK_WIDTH) / 2;

  const leftOmega = vLeft / WHEEL_RADIUS;
  const rightOmega = vRight / WHEEL_RADIUS;

  const leftRpm = Math.round((leftOmega / (2 * Math.PI)) * 60);
  const rightRpm = Math.round((rightOmega / (2 * Math.PI)) * 60);

  const nextHeading = pose.heading + omega * clampedDt;
  const nextX = pose.x + Math.sin(nextHeading) * v * clampedDt;
  const nextZ = pose.z + Math.cos(nextHeading) * v * clampedDt;

  let finalX = clampToArena(nextX);
  let finalZ = clampToArena(nextZ);
  let collided = finalX !== nextX || finalZ !== nextZ;

  // Circle vs AABB obstacle collision resolution
  for (const obs of obstacles) {
    const [dx, dz] = obstacleOffset(finalX, finalZ, obs);
    const distSq = dx * dx + dz * dz;
    if (distSq < ROBOT_COLLISION_RADIUS ** 2 - 1e-8) {
      collided = true;
      if (distSq === 0) {
        const localX = finalX - obs.x;
        const localZ = finalZ - obs.z;
        if (obs.width / 2 - Math.abs(localX) < obs.depth / 2 - Math.abs(localZ)) {
          finalX = obs.x + Math.sign(localX || finalX - pose.x || 1) * (obs.width / 2 + ROBOT_COLLISION_RADIUS);
        } else {
          finalZ = obs.z + Math.sign(localZ || finalZ - pose.z || 1) * (obs.depth / 2 + ROBOT_COLLISION_RADIUS);
        }
      } else {
        const dist = Math.sqrt(distSq);
        const overlap = ROBOT_COLLISION_RADIUS - dist;
        finalX += (dx / dist) * overlap;
        finalZ += (dz / dist) * overlap;
      }
      finalX = clampToArena(finalX);
      finalZ = clampToArena(finalZ);
    }
  }

  // Swivel caster follows velocity vector smoothly
  let targetSwivel = pose.casterSwivelAngle;
  if (Math.abs(v) > 0.05 || Math.abs(omega) > 0.05) {
    targetSwivel = Math.atan2(-omega * 0.8, v >= 0 ? 1 : -1);
  }
  const swivelLerp = 1 - Math.exp(-10 * clampedDt);
  const casterSwivelAngle =
    pose.casterSwivelAngle + (targetSwivel - pose.casterSwivelAngle) * swivelLerp;

  const actualTravel = (finalX - pose.x) * Math.sin(nextHeading) + (finalZ - pose.z) * Math.cos(nextHeading);
  const travelInDriveDirection = Math.max(0, Math.min(Math.abs(v) * clampedDt, Math.sign(v) * actualTravel));
  const drivenTravel = Math.sign(v) * travelInDriveDirection;
  const actualSpeed = clampedDt > 0 ? drivenTravel / clampedDt : 0;
  return {
    collided,
    pose: {
      x: finalX,
      z: finalZ,
      heading: nextHeading,
      leftWheelAngle: pose.leftWheelAngle + leftOmega * clampedDt,
      rightWheelAngle: pose.rightWheelAngle + rightOmega * clampedDt,
      casterSwivelAngle,
      casterRollAngle: pose.casterRollAngle + drivenTravel / 0.14,
      leftRpm,
      rightRpm,
      linearVelocity: Number(((collided ? actualSpeed : v) * 0.1).toFixed(2)),
      angularVelocity: Number(omega.toFixed(2)),
    },
  };
}

/**
 * Computes 3D exploded view translation vectors for each component group for t in [0, 1].
 */
export function computeExplodedOffsets(t: number): ExplodedOffsets {
  const factor = Math.max(0, Math.min(1, t));
  const z = (v: number) => (v === 0 ? 0 : v);
  return {
    chassis: [0, 0, 0],
    motors: [0, z(-0.55 * factor), 0],
    leftWheel: [z(0.95 * factor), z(-0.35 * factor), 0],
    rightWheel: [z(-0.95 * factor), z(-0.35 * factor), 0],
    frontCaster: [0, z(-0.75 * factor), z(0.45 * factor)],
    rearCaster: [0, z(-0.75 * factor), z(-0.45 * factor)],
    battery: [0, z(0.35 * factor), 0],
    wavesharePcb: [0, z(0.85 * factor), 0],
    antennas: [0, z(0.45 * factor), z(-0.75 * factor)],
    jetsonNano: [0, z(1.55 * factor), 0],
    cameraAssy: [0, z(0.55 * factor), z(1.15 * factor)],
    rplidarAssy: [0, z(2.45 * factor), 0],
  };
}

/**
 * Returns component group visibility and power state for each of the 7 assembly steps.
 */
export function computeAssemblyStepState(stepIndex: number): AssemblyStepVisibility {
  const s = Math.max(1, Math.min(7, Math.round(stepIndex)));
  return {
    step: s,
    chassis: true,
    motors: s >= 1,
    casters: s >= 1,
    smaConnectors: s >= 1,
    wheels: s >= 2,
    battery: s >= 3,
    wavesharePcb: s >= 3,
    jetsonNano: s >= 4,
    cameraAssy: s >= 5,
    rplidarAssy: s >= 6,
    antennas: s >= 7,
    powerOn: s >= 7,
  };
}

/**
 * Computes live telemetry readout based on robot pose, Lidar state, and elapsed time.
 */
export function computeTelemetry(
  pose: RobotPose,
  lidarActive: boolean,
  powerOn: boolean,
  elapsedSec: number
): TelemetryData {
  if (!powerOn) {
    return {
      batteryVoltage: 0,
      batteryPercent: 0,
      cellVoltages: [0, 0, 0],
      currentDrawAmps: 0,
      powerWatts: 0,
      leftRpm: 0,
      rightRpm: 0,
      lidarHz: 0,
      lidarAngleDeg: 0,
      cpuTempC: 28.0,
      gpuLoadPercent: 0,
      ipAddress: 'OFFLINE',
      rosStatus: 'STANDBY',
    };
  }

  // Slow realistic discharge from 12.60V down to 11.40V over time
  const baseDrop = Math.min(1.1, (elapsedSec / 1800) * 1.1);
  const motorLoad =
    (Math.abs(pose.leftRpm) + Math.abs(pose.rightRpm)) / 420; // 0..1
  const sag = motorLoad * 0.22;
  const voltage = Number(Math.max(9.9, 12.6 - baseDrop - sag).toFixed(2));
  const percent = Math.round(
    Math.max(0, Math.min(100, ((voltage - 9.6) / (12.6 - 9.6)) * 100))
  );
  const c1 = Number((voltage / 3).toFixed(2));
  const c2 = Number((voltage / 3 - 0.01).toFixed(2));
  const c3 = Number((voltage - c1 - c2).toFixed(2));

  const baseAmps = 0.85 + (lidarActive ? 0.35 : 0);
  const motorAmps = motorLoad * 2.1;
  const currentDrawAmps = Number((baseAmps + motorAmps).toFixed(2));
  const powerWatts = Number((voltage * currentDrawAmps).toFixed(1));

  const lidarAngleDeg = Math.round((elapsedSec * 360 * 5.5) % 360);
  const cpuTempC = Number((44.5 + motorLoad * 8.2 + Math.sin(elapsedSec * 0.5) * 0.6).toFixed(1));
  const gpuLoadPercent = Math.min(
    98,
    Math.round(18 + (lidarActive ? 24 : 0) + motorLoad * 42)
  );

  return {
    batteryVoltage: voltage,
    batteryPercent: percent,
    cellVoltages: [c1, c2, c3],
    currentDrawAmps,
    powerWatts,
    leftRpm: pose.leftRpm,
    rightRpm: pose.rightRpm,
    lidarHz: lidarActive ? 8000 : 0,
    lidarAngleDeg,
    cpuTempC,
    gpuLoadPercent,
    ipAddress: '192.168.1.108',
    rosStatus: lidarActive ? 'SCANNING' : 'ACTIVE',
  };
}
