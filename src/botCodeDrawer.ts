import * as THREE from 'three';
import {
  stepDifferentialDrive,
  type RobotPose,
  type ObstacleBox,
} from './kinematics';
import {
  stepMazePose,
  LIDAR_SAFETY_STOP_M,
} from './apriltagNavigator';
import type { AprilTagMazeSceneHandles } from './apriltagMazeScene';

export type BotCommand =
  | { type: 'move'; distanceM: number } // + forward, - backward
  | { type: 'turn'; angleDeg: number } // + left, - right
  | { type: 'pen'; down: boolean }
  | { type: 'color'; hex: string }
  | { type: 'clear' };

export interface ParseResult {
  ok: boolean;
  commands: BotCommand[];
  error?: string;
  errorLine?: number;
}

export const CODE_PRESET_SQUARE = `clear()
color("#76B900")
pen_down()
repeat(4) {
  forward(0.8)
  left(90)
}`;

export const CODE_PRESET_TRIANGLE = `clear()
color("#00a8ff")
pen_down()
repeat(3) {
  forward(0.8)
  left(120)
}`;

export const CODE_PRESET_STAR = `clear()
color("#D94382")
pen_down()
repeat(5) {
  forward(0.85)
  left(144)
}`;

const MAX_EXPANDED_COMMANDS = 400;
const MAX_REPEAT_COUNT = 50;
const MAX_REPEAT_DEPTH = 16;

function appendPolygon(out: BotCommand[], sides: number, sideLength: number): void {
  out.push({ type: 'pen', down: true });
  for (let i = 0; i < sides; i++) {
    out.push({ type: 'move', distanceM: sideLength });
    out.push({ type: 'turn', angleDeg: 360 / sides });
  }
}

function appendArc(out: BotCommand[], radius: number, angleDeg: number): void {
  // The half turns align each chord with the circle while preserving the end tangent.
  const segments = Math.ceil(Math.abs(angleDeg) / 15);
  const turn = angleDeg / segments;
  const chord = 2 * radius * Math.sin(THREE.MathUtils.degToRad(Math.abs(turn) / 2));
  out.push({ type: 'turn', angleDeg: turn / 2 });
  for (let i = 0; i < segments; i++) {
    out.push({ type: 'move', distanceM: chord });
    out.push({ type: 'turn', angleDeg: i === segments - 1 ? turn / 2 : turn });
  }
}

/**
 * Safe custom parser for JetBot floor-drawing commands (ZERO eval / new Function).
 * Supports:
 * - forward(m) / tien(m)
 * - backward(m) / lui(m)
 * - left(deg) / trai(deg)
 * - right(deg) / phai(deg)
 * - square(m) / hinh_vuong(m)
 * - triangle(m) / hinh_tam_giac(m)
 * - polygon(sides, m), circle(radius), arc(radius, deg)
 * - repeat(n) { ... }
 * - pen_down() / ha_but(), pen_up() / nhac_but()
 * - color("#hex") / mau("#hex")
 * - clear() / xoa()
 */
export function parseBotCode(source: string): ParseResult {
  const commands: BotCommand[] = [];
  const src = source ?? '';
  let pos = 0;
  let line = 1;

  const skipWsAndComments = () => {
    while (pos < src.length) {
      const ch = src[pos];
      if (ch === '\n') {
        line++;
        pos++;
      } else if (ch === ' ' || ch === '\t' || ch === '\r' || ch === ';') {
        pos++;
      } else if (ch === '#' || (ch === '/' && src[pos + 1] === '/')) {
        while (pos < src.length && src[pos] !== '\n') pos++;
      } else {
        break;
      }
    }
  };

  const readIdent = (): string => {
    const start = pos;
    while (pos < src.length && /[a-zA-Z0-9_]/.test(src[pos])) pos++;
    return src.slice(start, pos);
  };

  const readParenContent = (): { text: string; err?: string } => {
    skipWsAndComments();
    if (src[pos] !== '(') {
      return { text: '', err: `Thiếu dấu '(' tại dòng ${line}` };
    }
    pos++; // skip '('
    const start = pos;
    while (pos < src.length && src[pos] !== ')' && src[pos] !== '\n') {
      pos++;
    }
    if (src[pos] !== ')') {
      return { text: '', err: `Thiếu dấu ')' tại dòng ${line}` };
    }
    const text = src.slice(start, pos).trim();
    pos++; // skip ')'
    return { text };
  };

  const parsePositiveNumber = (
    raw: string,
    cmdName: string,
    cmdLine: number,
    maxVal: number
  ): { val: number; err?: string } => {
    if (!raw) {
      return {
        val: 0,
        err: `Lệnh ${cmdName}() cần 1 tham số số tại dòng ${cmdLine}`,
      };
    }
    const n = Number(raw);
    if (!Number.isFinite(n) || n <= 0 || n > maxVal) {
      return {
        val: 0,
        err: `Tham số của ${cmdName}(${raw}) không hợp lệ (0 < giá trị ≤ ${maxVal}) tại dòng ${cmdLine}`,
      };
    }
    return { val: n };
  };

  const parseBlock = (depth: number): ParseResult => {
    const out: BotCommand[] = [];
    while (pos < src.length) {
      skipWsAndComments();
      if (pos >= src.length) break;

      if (src[pos] === '}') {
        if (depth > 0) {
          pos++; // consume '}'
          return { ok: true, commands: out };
        }
        return {
          ok: false,
          commands: [],
          error: `Dư dấu '}' không có khối repeat tại dòng ${line}`,
          errorLine: line,
        };
      }

      const cmdLine = line;
      const nameRaw = readIdent();
      if (!nameRaw) {
        return {
          ok: false,
          commands: [],
          error: `Ký tự không hợp lệ '${src[pos]}' tại dòng ${cmdLine}`,
          errorLine: cmdLine,
        };
      }
      const name = nameRaw.toLowerCase();
      const argRes = readParenContent();
      if (argRes.err) {
        return {
          ok: false,
          commands: [],
          error: argRes.err,
          errorLine: cmdLine,
        };
      }
      const arg = argRes.text;

      if (name === 'repeat' || name === 'lap') {
        if (depth >= MAX_REPEAT_DEPTH) {
          return {
            ok: false,
            commands: [],
            error: `repeat chỉ hỗ trợ tối đa ${MAX_REPEAT_DEPTH} khối lồng nhau (dòng ${cmdLine})`,
            errorLine: cmdLine,
          };
        }
        const countRes = parsePositiveNumber(arg, nameRaw, cmdLine, MAX_REPEAT_COUNT);
        if (countRes.err || !Number.isInteger(countRes.val)) {
          return {
            ok: false,
            commands: [],
            error:
              countRes.err ??
              `Số lần lặp repeat(${arg}) phải là số nguyên dương ≤ ${MAX_REPEAT_COUNT} tại dòng ${cmdLine}`,
            errorLine: cmdLine,
          };
        }
        skipWsAndComments();
        if (src[pos] !== '{') {
          return {
            ok: false,
            commands: [],
            error: `Thiếu dấu '{' sau repeat(${arg}) tại dòng ${cmdLine}`,
            errorLine: cmdLine,
          };
        }
        pos++; // consume '{'
        const inner = parseBlock(depth + 1);
        if (!inner.ok) return inner;
        for (let r = 0; r < countRes.val; r++) {
          for (const c of inner.commands) {
            out.push(c);
            if (out.length > MAX_EXPANDED_COMMANDS) {
              return {
                ok: false,
                commands: [],
                error: `Chương trình vượt quá ${MAX_EXPANDED_COMMANDS} lệnh (dòng ${cmdLine})`,
                errorLine: cmdLine,
              };
            }
          }
        }
      } else if (name === 'forward' || name === 'tien') {
        const n = parsePositiveNumber(arg, nameRaw, cmdLine, 10);
        if (n.err) return { ok: false, commands: [], error: n.err, errorLine: cmdLine };
        out.push({ type: 'move', distanceM: n.val });
      } else if (name === 'backward' || name === 'lui') {
        const n = parsePositiveNumber(arg, nameRaw, cmdLine, 10);
        if (n.err) return { ok: false, commands: [], error: n.err, errorLine: cmdLine };
        out.push({ type: 'move', distanceM: -n.val });
      } else if (name === 'left' || name === 'trai') {
        const n = parsePositiveNumber(arg, nameRaw, cmdLine, 720);
        if (n.err) return { ok: false, commands: [], error: n.err, errorLine: cmdLine };
        out.push({ type: 'turn', angleDeg: n.val });
      } else if (name === 'right' || name === 'phai') {
        const n = parsePositiveNumber(arg, nameRaw, cmdLine, 720);
        if (n.err) return { ok: false, commands: [], error: n.err, errorLine: cmdLine };
        out.push({ type: 'turn', angleDeg: -n.val });
      } else if (['square', 'hinh_vuong', 'triangle', 'hinh_tam_giac'].includes(name)) {
        const n = parsePositiveNumber(arg, nameRaw, cmdLine, 5);
        if (n.err) return { ok: false, commands: [], error: n.err, errorLine: cmdLine };
        appendPolygon(out, name === 'square' || name === 'hinh_vuong' ? 4 : 3, n.val);
      } else if (name === 'polygon') {
        const [sideCount, length, ...extra] = arg.split(',');
        const sides = Number(sideCount);
        const size = parsePositiveNumber(length?.trim() ?? '', nameRaw, cmdLine, 5);
        if (!Number.isInteger(sides) || sides < 3 || sides > 50 || size.err || extra.length) {
          return {
            ok: false,
            commands: [],
            error: `Dùng polygon(số_cạnh, độ_dài_cạnh) với 3–50 cạnh và độ dài trên 0 đến 5 m (dòng ${cmdLine})`,
            errorLine: cmdLine,
          };
        }
        appendPolygon(out, sides, size.val);
      } else if (name === 'circle' || name === 'arc') {
        const args = arg.split(',');
        const radius = parsePositiveNumber(args[0].trim(), nameRaw, cmdLine, 5);
        const angle = name === 'circle' ? 360 : Number(args[1]);
        if (args.length !== (name === 'circle' ? 1 : 2) ||
            !Number.isFinite(angle) || angle === 0 || Math.abs(angle) > 360) {
          return {
            ok: false,
            commands: [],
            error: `Dùng circle(bán_kính) hoặc arc(bán_kính, góc), với góc khác 0 từ −360° đến 360° (dòng ${cmdLine})`,
            errorLine: cmdLine,
          };
        }
        if (radius.err) return { ok: false, commands: [], error: radius.err, errorLine: cmdLine };
        if (name === 'circle') out.push({ type: 'pen', down: true });
        appendArc(out, radius.val, angle);
      } else if (name === 'pen_down' || name === 'ha_but') {
        out.push({ type: 'pen', down: true });
      } else if (name === 'pen_up' || name === 'nhac_but') {
        out.push({ type: 'pen', down: false });
      } else if (name === 'clear' || name === 'xoa') {
        out.push({ type: 'clear' });
      } else if (name === 'color' || name === 'mau') {
        const match = arg.match(/^(["'])(#[0-9a-fA-F]{3}(?:[0-9a-fA-F]{3})?)\1$/);
        if (!match) {
          return {
            ok: false,
            commands: [],
            error: `Màu không hợp lệ ở dòng ${cmdLine}. Ví dụ: color("#76B900")`,
            errorLine: cmdLine,
          };
        }
        out.push({ type: 'color', hex: match[2] });
      } else {
        return {
          ok: false,
          commands: [],
          error: `Lệnh không hỗ trợ '${nameRaw}' tại dòng ${cmdLine}`,
          errorLine: cmdLine,
        };
      }

      if (out.length > MAX_EXPANDED_COMMANDS) {
        return {
          ok: false,
          commands: [],
          error: `Chương trình vượt quá ${MAX_EXPANDED_COMMANDS} lệnh`,
          errorLine: cmdLine,
        };
      }
    }

    if (depth > 0) {
      return {
        ok: false,
        commands: [],
        error: `Thiếu dấu '}' đóng khối repeat`,
        errorLine: line,
      };
    }

    return { ok: true, commands: out };
  };

  const parsed = parseBlock(0);
  if (!parsed.ok) return parsed;
  commands.push(...parsed.commands);

  if (commands.length === 0) {
    return {
      ok: false,
      commands: [],
      error: 'Chưa có lệnh nào để chạy.',
      errorLine: 1,
    };
  }

  return { ok: true, commands };
}

interface StrokeSegment {
  color: string;
  points: Array<[number, number]>;
  mesh: THREE.Mesh;
  material: THREE.MeshBasicMaterial;
}

/**
 * Renders crisp, continuous 3D ribbon strokes on the floor as JetBot moves.
 * Uses flat triangle-strip meshes (not 1px gl.LINE) so lines stay clearly visible on all GPUs.
 */
export class FloorTrailRenderer {
  public readonly root = new THREE.Group();
  public penDown = true;
  public currentColor = '#76B900';

  private strokes: StrokeSegment[] = [];
  private activeStroke: StrokeSegment | null = null;
  private ribbonHalfWidth = 0.016;
  private floorY = 0.006;
  private minStepDist = 0.012;

  constructor(name = 'bot_floor_trail') {
    this.root.name = name;
  }

  public configureScale(ribbonHalfWidth: number, floorY: number, minStepDist: number): void {
    this.ribbonHalfWidth = ribbonHalfWidth;
    this.floorY = floorY;
    this.minStepDist = minStepDist;
  }

  public setPenDown(down: boolean): void {
    if (this.penDown === down) return;
    this.penDown = down;
    if (!down) {
      this.activeStroke = null;
    }
  }

  public setColor(hex: string): void {
    if (this.currentColor.toLowerCase() === hex.toLowerCase()) return;
    this.currentColor = hex;
    // Start a fresh stroke segment for the new color
    this.activeStroke = null;
  }

  public startNewStrokeAt(x: number, z: number): void {
    this.activeStroke = null;
    if (this.penDown) {
      this.recordPoint(x, z, true);
    }
  }

  public recordPoint(x: number, z: number, force = false): void {
    if (!this.penDown) return;

    if (!this.activeStroke) {
      const geo = new THREE.BufferGeometry();
      const mat = new THREE.MeshBasicMaterial({
        color: new THREE.Color(this.currentColor),
        side: THREE.DoubleSide,
        polygonOffset: true,
        polygonOffsetFactor: -3,
        polygonOffsetUnits: -3,
      });
      const mesh = new THREE.Mesh(geo, mat);
      mesh.frustumCulled = false;
      mesh.renderOrder = 5;
      this.root.add(mesh);

      this.activeStroke = {
        color: this.currentColor,
        points: [[x, z]],
        mesh,
        material: mat,
      };
      this.strokes.push(this.activeStroke);
      return;
    }

    const pts = this.activeStroke.points;
    const last = pts[pts.length - 1];
    const dist = Math.hypot(x - last[0], z - last[1]);
    if (!force && dist < this.minStepDist) return;

    pts.push([x, z]);
    this.rebuildStrokeGeometry(this.activeStroke);
  }

  private rebuildStrokeGeometry(stroke: StrokeSegment): void {
    const pts = stroke.points;
    if (pts.length < 2) return;

    const hw = this.ribbonHalfWidth;
    const y = this.floorY;
    const segCount = pts.length - 1;
    // Each segment is a clean quad (2 triangles = 6 vertices) + mitered overlap via endpoint extension
    const positions = new Float32Array(segCount * 6 * 3);
    let idx = 0;

    for (let i = 0; i < segCount; i++) {
      const [x0, z0] = pts[i];
      const [x1, z1] = pts[i + 1];
      const dx = x1 - x0;
      const dz = z1 - z0;
      const len = Math.hypot(dx, dz);
      if (len < 1e-6) continue;

      const ux = dx / len;
      const uz = dz / len;
      const nx = -uz * hw;
      const nz = ux * hw;

      // Slight cap overlap (hw * 0.6) so 90° and 120° corners look crisp with zero gaps
      const ex0 = x0 - ux * hw * 0.55;
      const ez0 = z0 - uz * hw * 0.55;
      const ex1 = x1 + ux * hw * 0.55;
      const ez1 = z1 + uz * hw * 0.55;

      const ax = ex0 + nx;
      const az = ez0 + nz;
      const bx = ex0 - nx;
      const bz = ez0 - nz;
      const cx = ex1 + nx;
      const cz = ez1 + nz;
      const dxp = ex1 - nx;
      const dzp = ez1 - nz;

      // Tri 1: a, b, c
      positions[idx++] = ax;
      positions[idx++] = y;
      positions[idx++] = az;
      positions[idx++] = bx;
      positions[idx++] = y;
      positions[idx++] = bz;
      positions[idx++] = cx;
      positions[idx++] = y;
      positions[idx++] = cz;

      // Tri 2: b, d, c
      positions[idx++] = bx;
      positions[idx++] = y;
      positions[idx++] = bz;
      positions[idx++] = dxp;
      positions[idx++] = y;
      positions[idx++] = dzp;
      positions[idx++] = cx;
      positions[idx++] = y;
      positions[idx++] = cz;
    }

    const oldGeo = stroke.mesh.geometry;
    const newGeo = new THREE.BufferGeometry();
    newGeo.setAttribute(
      'position',
      new THREE.BufferAttribute(positions.subarray(0, idx), 3)
    );
    stroke.mesh.geometry = newGeo;
    oldGeo.dispose();
  }

  public clear(): void {
    for (const s of this.strokes) {
      this.root.remove(s.mesh);
      s.mesh.geometry.dispose();
      s.material.dispose();
    }
    this.strokes = [];
    this.activeStroke = null;
  }

  public getStats(): { strokeCount: number; totalPoints: number; totalLengthUnits: number } {
    let totalPoints = 0;
    let totalLengthUnits = 0;
    for (const s of this.strokes) {
      totalPoints += s.points.length;
      for (let i = 1; i < s.points.length; i++) {
        totalLengthUnits += Math.hypot(
          s.points[i][0] - s.points[i - 1][0],
          s.points[i][1] - s.points[i - 1][1]
        );
      }
    }
    return {
      strokeCount: this.strokes.length,
      totalPoints,
      totalLengthUnits: Number(totalLengthUnits.toFixed(3)),
    };
  }

  public dispose(): void {
    this.clear();
  }
}

export interface CodeExecutionContext {
  mode: 'simulator' | 'apriltag';
  pose: RobotPose;
  dt: number;
  // Mode 03 simulator obstacles & scale (1m -> 3.5 scene units so 0.8m square fits comfortably around origin)
  simulatorObstacles?: ObstacleBox[];
  simulatorUnitsPerMeter?: number;
  // Mode 05 maze handles & live front LIDAR distance in meters
  maze?: AprilTagMazeSceneHandles;
  frontLidarDistM?: number;
}

export interface CodeExecutorStatus {
  running: boolean;
  finished: boolean;
  stoppedReason: string;
  currentStepIndex: number;
  totalSteps: number;
  penDown: boolean;
  color: string;
}

/**
 * Step-by-step real-time code execution engine driving JetBot via differential kinematics
 * and continuously updating FloorTrailRenderer as the robot moves.
 */
export class BotCodeExecutor {
  public readonly trail: FloorTrailRenderer;
  public running = false;
  public finished = false;
  public stoppedReason = 'Sẵn sàng';

  private queue: BotCommand[] = [];
  private stepIndex = 0;
  private remainingMoveUnits = 0;
  private moveDirSign = 1;
  private remainingTurnRad = 0;
  private turnDirSign = 1;
  private activeCmdInitialized = false;

  constructor(trail?: FloorTrailRenderer) {
    this.trail = trail ?? new FloorTrailRenderer();
  }

  public start(
    commands: BotCommand[],
    startPose: RobotPose,
    mode: 'simulator' | 'apriltag'
  ): void {
    this.queue = [...commands];
    this.stepIndex = 0;
    this.running = true;
    this.finished = false;
    this.activeCmdInitialized = false;
    this.stoppedReason = 'Đang chạy code...';

    if (mode === 'apriltag') {
      this.trail.configureScale(0.015, 0.006, 0.012);
    } else {
      this.trail.configureScale(0.055, 0.012, 0.04);
    }

    this.trail.startNewStrokeAt(startPose.x, startPose.z);
  }

  public stop(reason = 'Đã dừng'): void {
    this.running = false;
    this.activeCmdInitialized = false;
    this.stoppedReason = reason;
  }

  public clearTrail(): void {
    this.trail.clear();
  }

  public step(ctx: CodeExecutionContext): RobotPose {
    if (!this.running) return ctx.pose;

    const clampedDt = Math.min(Math.max(ctx.dt, 0), 0.05);
    const unitsPerMeter =
      ctx.mode === 'apriltag' ? 1.0 : (ctx.simulatorUnitsPerMeter ?? 3.5);
    let pose = ctx.pose;

    // Process zero-duration commands (clear, color, pen) immediately
    while (this.stepIndex < this.queue.length) {
      const cmd = this.queue[this.stepIndex];
      if (cmd.type === 'clear') {
        this.trail.clear();
        this.trail.startNewStrokeAt(pose.x, pose.z);
        this.stepIndex++;
      } else if (cmd.type === 'color') {
        this.trail.setColor(cmd.hex);
        if (this.trail.penDown) this.trail.recordPoint(pose.x, pose.z, true);
        this.stepIndex++;
      } else if (cmd.type === 'pen') {
        this.trail.setPenDown(cmd.down);
        if (cmd.down) this.trail.recordPoint(pose.x, pose.z, true);
        this.stepIndex++;
      } else {
        break;
      }
    }

    if (this.stepIndex >= this.queue.length) {
      this.running = false;
      this.finished = true;
      this.stoppedReason = 'Hoàn tất vẽ quỹ đạo';
      return {
        ...pose,
        leftRpm: 0,
        rightRpm: 0,
        linearVelocity: 0,
        angularVelocity: 0,
      };
    }

    const active = this.queue[this.stepIndex];
    if (clampedDt <= 1e-5) return pose;

    if (active.type === 'move') {
      if (!this.activeCmdInitialized) {
        this.remainingMoveUnits = Math.abs(active.distanceM) * unitsPerMeter;
        this.moveDirSign = active.distanceM >= 0 ? 1 : -1;
        this.activeCmdInitialized = true;
        this.trail.recordPoint(pose.x, pose.z, true);
      }

      // Mode 05 Safety checks: LIDAR <= 0.50 m and Red Line boundary
      if (ctx.mode === 'apriltag' && ctx.maze) {
        if (
          this.moveDirSign > 0 &&
          ctx.frontLidarDistM !== undefined &&
          ctx.frontLidarDistM <= LIDAR_SAFETY_STOP_M
        ) {
          this.stop(
            `Dừng an toàn: vật cản LIDAR ${ctx.frontLidarDistM.toFixed(2)}m ≤ 0.50m`
          );
          return {
            ...pose,
            leftRpm: 0,
            rightRpm: 0,
            linearVelocity: 0,
            angularVelocity: 0,
          };
        }

        const lookDist = 0.08 * this.moveDirSign;
        const probeX = pose.x + Math.sin(pose.heading) * lookDist;
        const probeZ = pose.z + Math.cos(pose.heading) * lookDist;
        if (ctx.maze.isOutsideRedLine(probeX, probeZ, 0.01)) {
          this.stop('Dừng an toàn: chạm giới hạn vạch đỏ');
          return {
            ...pose,
            leftRpm: 0,
            rightRpm: 0,
            linearVelocity: 0,
            angularVelocity: 0,
          };
        }
      }

      if (ctx.mode === 'apriltag' && ctx.maze) {
        const nominalSpeedMps = 0.45;
        const maxStepDist = nominalSpeedMps * clampedDt;
        const stepDist = Math.min(this.remainingMoveUnits, maxStepDist);
        const speedMps =
          clampedDt > 1e-5 ? (stepDist / clampedDt) * this.moveDirSign : 0;

        const prevX = pose.x;
        const prevZ = pose.z;
        const res = stepMazePose(pose, speedMps, 0, clampedDt, ctx.maze);
        pose = res.pose;

        const actualDist = Math.hypot(pose.x - prevX, pose.z - prevZ);
        this.remainingMoveUnits -= actualDist;
        this.trail.recordPoint(pose.x, pose.z);

        if (res.collided || res.hitRedLine) {
          this.stop(
            res.hitRedLine
              ? 'Dừng an toàn: chạm vạch đỏ'
              : 'Dừng an toàn: chạm vật cản'
          );
          return pose;
        }
      } else {
        // Mode 03 simulator differential drive (stepDifferentialDrive maxLinearSpeed = 3.2 units/s)
        const nominalSpeedUnits = 2.24; // throttle = 0.7
        const maxStepDist = nominalSpeedUnits * clampedDt;
        const stepDist = Math.min(this.remainingMoveUnits, maxStepDist);
        const throttle =
          clampedDt > 1e-5
            ? ((stepDist / clampedDt) / 3.2) * this.moveDirSign
            : 0;

        const prevX = pose.x;
        const prevZ = pose.z;
        const res = stepDifferentialDrive(
          pose,
          { throttle, steering: 0, speedMultiplier: 1.0 },
          clampedDt,
          ctx.simulatorObstacles ?? []
        );
        pose = res.pose;

        const actualDist = Math.hypot(pose.x - prevX, pose.z - prevZ);
        this.remainingMoveUnits -= actualDist;
        this.trail.recordPoint(pose.x, pose.z);

        if (res.collided) {
          this.stop('Dừng an toàn: chạm vật cản');
          return pose;
        }
      }

      if (this.remainingMoveUnits <= 1e-7 * unitsPerMeter) {
        this.trail.recordPoint(pose.x, pose.z, true);
        this.activeCmdInitialized = false;
        this.stepIndex++;
      }
    } else if (active.type === 'turn') {
      if (!this.activeCmdInitialized) {
        this.remainingTurnRad = THREE.MathUtils.degToRad(
          Math.abs(active.angleDeg)
        );
        this.turnDirSign = active.angleDeg >= 0 ? 1 : -1; // + = left (+omega), - = right (-omega)
        this.activeCmdInitialized = true;
      }

      const nominalOmega = 1.9; // rad/s (~109 deg/s)
      const maxTurn = nominalOmega * clampedDt;
      const stepTurn = Math.min(this.remainingTurnRad, maxTurn);
      const omega =
        clampedDt > 1e-5 ? (stepTurn / clampedDt) * this.turnDirSign : 0;

      if (ctx.mode === 'apriltag' && ctx.maze) {
        const res = stepMazePose(pose, 0, omega, clampedDt, ctx.maze);
        pose = res.pose;
      } else {
        // In stepDifferentialDrive, omega = -steering * 2.6 -> steering = -omega / 2.6
        const steering = -omega / 2.6;
        const res = stepDifferentialDrive(
          pose,
          { throttle: 0, steering, speedMultiplier: 1.0 },
          clampedDt,
          ctx.simulatorObstacles ?? []
        );
        pose = res.pose;
      }

      this.remainingTurnRad -= stepTurn;
      if (this.remainingTurnRad <= 1e-7) {
        this.activeCmdInitialized = false;
        this.stepIndex++;
      }
    }

    return pose;
  }

  public getStatus(): CodeExecutorStatus {
    return {
      running: this.running,
      finished: this.finished,
      stoppedReason: this.stoppedReason,
      currentStepIndex: Math.min(this.stepIndex, this.queue.length),
      totalSteps: this.queue.length,
      penDown: this.trail.penDown,
      color: this.trail.currentColor,
    };
  }
}
