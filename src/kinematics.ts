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
const ARENA_HALF_SIZE = 13.5;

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
  const maxAngularSpeed = 2.6 * mult; // rad / s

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

  let finalX = nextX;
  let finalZ = nextZ;
  let collided = false;

  // Arena perimeter clamp
  if (Math.abs(finalX) > ARENA_HALF_SIZE) {
    finalX = Math.sign(finalX) * ARENA_HALF_SIZE;
    collided = true;
  }
  if (Math.abs(finalZ) > ARENA_HALF_SIZE) {
    finalZ = Math.sign(finalZ) * ARENA_HALF_SIZE;
    collided = true;
  }

  // Circle vs AABB obstacle collision resolution
  for (const obs of obstacles) {
    const halfW = obs.width / 2;
    const halfD = obs.depth / 2;
    const closestX = Math.max(obs.x - halfW, Math.min(finalX, obs.x + halfW));
    const closestZ = Math.max(obs.z - halfD, Math.min(finalZ, obs.z + halfD));
    const dx = finalX - closestX;
    const dz = finalZ - closestZ;
    const distSq = dx * dx + dz * dz;
    if (distSq < ROBOT_COLLISION_RADIUS * ROBOT_COLLISION_RADIUS) {
      collided = true;
      const dist = Math.sqrt(distSq) || 0.001;
      const overlap = ROBOT_COLLISION_RADIUS - dist;
      finalX += (dx / dist) * overlap;
      finalZ += (dz / dist) * overlap;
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

  return {
    collided,
    pose: {
      x: finalX,
      z: finalZ,
      heading: nextHeading,
      leftWheelAngle: pose.leftWheelAngle + leftOmega * clampedDt,
      rightWheelAngle: pose.rightWheelAngle + rightOmega * clampedDt,
      casterSwivelAngle,
      casterRollAngle: pose.casterRollAngle + (v / 0.14) * clampedDt,
      leftRpm,
      rightRpm,
      linearVelocity: Number((v * 0.1).toFixed(2)), // convert to m/s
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
