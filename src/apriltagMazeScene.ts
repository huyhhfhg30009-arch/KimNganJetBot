import * as THREE from 'three';
import {
  createAprilTagTexture,
  createTagLabelTexture,
} from './apriltagTextures';

/**
 * Physical room & maze constants (1 Three.js unit = 1.00 m exact).
 */
export const ROOM_SIZE_M = 4.0;
export const ROOM_HALF_M = ROOM_SIZE_M / 2; // 2.00 m
export const WALL_HEIGHT_M = 0.6;
export const WALL_THICKNESS_M = 0.06;
export const RED_LINE_HALF_M = 1.84; // Red boundary tape inset from walls
export const SAFE_ROBOT_HALF_M = 1.69; // Robot center limit (radius ~0.115 m stays strictly inside red line)
export const ROBOT_RADIUS_M = 0.115;
export const TAG_SIZE_M = 0.15; // Exact 15 cm AprilTag pattern
export const TAG_CENTER_Y_M = 0.115; // Aligned with JetBot CSI IMX219 lens height (~0.085-0.115 m)

export const MAZE_START_POSE = {
  x: 0.0,
  z: -0.35,
  heading: -0.32, // Slightly angled right so scanning LEFT sweeps across TAG 0 cleanly
};

export interface AprilTagBoard {
  tagId: number;
  label: string;
  group: THREE.Group;
  tagFaceMesh: THREE.Mesh;
  dragHitMesh: THREE.Mesh;
  defaultPos: [number, number];
  defaultRotY: number;
}

export interface MazeObstacle {
  id: string;
  kind: 'box' | 'cylinder';
  mesh: THREE.Mesh;
  x: number;
  z: number;
  width: number;
  depth: number;
  height: number;
  radius?: number;
  draggable: boolean;
}

export interface RedZoneBox {
  minX: number;
  maxX: number;
  minZ: number;
  maxZ: number;
}

export interface AprilTagMazeSceneHandles {
  root: THREE.Group;
  tagBoards: AprilTagBoard[];
  wallMeshes: THREE.Mesh[];
  obstacles: MazeObstacle[];
  redZones: RedZoneBox[];
  getOccluders: () => THREE.Object3D[];
  getLidarTargets: () => THREE.Object3D[];
  getDraggables: () => THREE.Object3D[];
  addPhysicalObstacle: (
    x: number,
    z: number,
    kind?: 'box' | 'cylinder'
  ) => MazeObstacle;
  removeCustomObstacles: () => void;
  resetLayout: () => void;
  isOutsideRedLine: (x: number, z: number, margin?: number) => boolean;
  clampInsideRedLine: (
    x: number,
    z: number
  ) => { x: number; z: number; hitRedLine: boolean };
  resolveObstacleCollisions: (
    x: number,
    z: number,
    robotRadius?: number
  ) => { x: number; z: number; collided: boolean };
  dispose: () => void;
}

/**
 * Generates a realistic matte concrete lab floor texture with crisp 0.50 m metric grid lines.
 */
function createLabFloorTexture(maxAnisotropy = 4): THREE.Texture {
  if (typeof document === 'undefined') {
    const tex = new THREE.DataTexture(new Uint8Array([207, 213, 220, 255]), 1, 1);
    tex.needsUpdate = true;
    return tex;
  }
  const canvas = document.createElement('canvas');
  canvas.width = 512;
  canvas.height = 512;
  const ctx = canvas.getContext('2d')!;

  // Matte light concrete base
  ctx.fillStyle = '#cfd5dc';
  ctx.fillRect(0, 0, 512, 512);

  // Subtle realistic surface grain
  for (let i = 0; i < 3600; i++) {
    const shade = 196 + Math.floor(Math.random() * 24);
    ctx.fillStyle = `rgb(${shade},${shade + 2},${shade + 5})`;
    ctx.fillRect(
      Math.floor(Math.random() * 512),
      Math.floor(Math.random() * 512),
      2,
      2
    );
  }

  // Thin 0.50 m tile seam lines (repeated 8x8 over 4.0m x 4.0m => 1 tile = 0.50 m)
  ctx.strokeStyle = 'rgba(71, 85, 105, 0.38)';
  ctx.lineWidth = 3;
  ctx.strokeRect(1.5, 1.5, 509, 509);

  // Subtle 0.25 m quarter hairlines
  ctx.strokeStyle = 'rgba(100, 116, 139, 0.14)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(256, 0);
  ctx.lineTo(256, 512);
  ctx.moveTo(0, 256);
  ctx.lineTo(512, 256);
  ctx.stroke();

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(ROOM_SIZE_M / 0.5, ROOM_SIZE_M / 0.5);
  tex.anisotropy = maxAnisotropy;
  return tex;
}

/**
 * Generates a realistic matte corrugated cardboard / lab crate texture for physical obstacles.
 */
function createCrateTexture(): THREE.Texture {
  if (typeof document === 'undefined') {
    const tex = new THREE.DataTexture(new Uint8Array([168, 137, 102, 255]), 1, 1);
    tex.needsUpdate = true;
    return tex;
  }
  const canvas = document.createElement('canvas');
  canvas.width = 256;
  canvas.height = 256;
  const ctx = canvas.getContext('2d')!;

  ctx.fillStyle = '#a88966';
  ctx.fillRect(0, 0, 256, 256);

  // Subtle cardboard fibers
  for (let i = 0; i < 900; i++) {
    const v = 148 + Math.floor(Math.random() * 34);
    ctx.fillStyle = `rgba(${v},${v - 26},${v - 54},0.35)`;
    ctx.fillRect(Math.random() * 256, Math.random() * 256, 8, 2);
  }

  // Packing tape strip & frame seam
  ctx.fillStyle = 'rgba(214, 198, 174, 0.55)';
  ctx.fillRect(108, 0, 40, 256);
  ctx.strokeStyle = 'rgba(92, 68, 42, 0.55)';
  ctx.lineWidth = 6;
  ctx.strokeRect(3, 3, 250, 250);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

/**
 * Builds the realistic 4.0 m x 4.0 m AprilTag Maze room with:
 * - Metric matte concrete floor (0.50 m grid)
 * - 0.60 m matte perimeter walls + subtle realistic corner baffles
 * - High-contrast red boundary lines (#dc2626) strictly enforced for safety
 * - 4 draggable official tag36h11 AprilTag signboards (ID 0..3, 0.15 m x 0.15 m)
 * - Draggable realistic physical obstacles (cardboard crate & lab cylinder)
 */
export function buildAprilTagMazeScene(
  maxAnisotropy = 4,
  castShadows = true
): AprilTagMazeSceneHandles {
  const root = new THREE.Group();
  root.name = 'apriltag_maze_room';
  root.visible = false;

  const wallMeshes: THREE.Mesh[] = [];
  const obstacles: MazeObstacle[] = [];
  const tagBoards: AprilTagBoard[] = [];
  const redZones: RedZoneBox[] = [];
  const disposables: Array<{ dispose: () => void }> = [];

  // 1. Matte Concrete Lab Floor (4.00 m x 4.00 m)
  const floorTex = createLabFloorTexture(maxAnisotropy);
  disposables.push(floorTex);
  const floorGeo = new THREE.PlaneGeometry(ROOM_SIZE_M, ROOM_SIZE_M).rotateX(
    -Math.PI / 2
  );
  const floorMat = new THREE.MeshStandardMaterial({
    map: floorTex,
    roughness: 0.9,
    metalness: 0.05,
  });
  disposables.push(floorGeo, floorMat);
  const floorMesh = new THREE.Mesh(floorGeo, floorMat);
  floorMesh.position.y = 0;
  floorMesh.receiveShadow = true;
  floorMesh.name = 'maze_floor';
  root.add(floorMesh);

  // Subtle dark outer skirt outside the 4m x 4m room so the room sits solidly
  const skirtGeo = new THREE.PlaneGeometry(18, 18).rotateX(-Math.PI / 2);
  const skirtMat = new THREE.MeshStandardMaterial({
    color: 0x1e242c,
    roughness: 0.95,
    metalness: 0.05,
  });
  disposables.push(skirtGeo, skirtMat);
  const skirtMesh = new THREE.Mesh(skirtGeo, skirtMat);
  skirtMesh.position.y = -0.008;
  root.add(skirtMesh);

  // Start pad subtle floor marking (clean realistic gray/white taped square at START)
  const startMarkGeo = new THREE.RingGeometry(0.11, 0.125, 32).rotateX(
    -Math.PI / 2
  );
  const startMarkMat = new THREE.MeshBasicMaterial({
    color: 0x334155,
    polygonOffset: true,
    polygonOffsetFactor: -1,
    polygonOffsetUnits: -1,
  });
  disposables.push(startMarkGeo, startMarkMat);
  const startMark = new THREE.Mesh(startMarkGeo, startMarkMat);
  startMark.position.set(MAZE_START_POSE.x, 0.002, MAZE_START_POSE.z);
  root.add(startMark);

  // 2. Neutral Realistic Perimeter Walls (Height 0.60 m)
  const wallMat = new THREE.MeshStandardMaterial({
    color: 0x9aa4b2,
    roughness: 0.88,
    metalness: 0.06,
  });
  const baseboardMat = new THREE.MeshStandardMaterial({
    color: 0x475569,
    roughness: 0.78,
    metalness: 0.12,
  });
  disposables.push(wallMat, baseboardMat);

  const perimeterSpecs: Array<[number, number, number, number]> = [
    [0, ROOM_HALF_M + WALL_THICKNESS_M / 2, ROOM_SIZE_M + WALL_THICKNESS_M * 2, WALL_THICKNESS_M], // North (+Z)
    [0, -ROOM_HALF_M - WALL_THICKNESS_M / 2, ROOM_SIZE_M + WALL_THICKNESS_M * 2, WALL_THICKNESS_M], // South (-Z)
    [ROOM_HALF_M + WALL_THICKNESS_M / 2, 0, WALL_THICKNESS_M, ROOM_SIZE_M], // Left (+X)
    [-ROOM_HALF_M - WALL_THICKNESS_M / 2, 0, WALL_THICKNESS_M, ROOM_SIZE_M], // Right (-X)
  ];

  for (const [wx, wz, ww, wd] of perimeterSpecs) {
    const geo = new THREE.BoxGeometry(ww, WALL_HEIGHT_M, wd);
    disposables.push(geo);
    const mesh = new THREE.Mesh(geo, wallMat);
    mesh.position.set(wx, WALL_HEIGHT_M / 2, wz);
    mesh.castShadow = castShadows;
    mesh.receiveShadow = true;
    mesh.name = 'maze_perimeter_wall';
    root.add(mesh);
    wallMeshes.push(mesh);

    // Low baseboard trim
    const trimGeo = new THREE.BoxGeometry(ww + 0.004, 0.045, wd + 0.004);
    disposables.push(trimGeo);
    const trim = new THREE.Mesh(trimGeo, baseboardMat);
    trim.position.set(wx, 0.0225, wz);
    root.add(trim);
  }

  // Two short, realistic corner maze partitions (do not block START->0->1->2->3 corridor)
  const innerWallSpecs: Array<{
    x: number;
    z: number;
    w: number;
    d: number;
  }> = [
    { x: -1.48, z: 1.38, w: 0.9, d: 0.06 }, // Top-right guide wall
    { x: 1.48, z: -1.38, w: 0.9, d: 0.06 }, // Bottom-left guide wall
  ];

  const redLineMat = new THREE.MeshBasicMaterial({
    color: 0xdc2626,
    polygonOffset: true,
    polygonOffsetFactor: -2,
    polygonOffsetUnits: -2,
  });
  disposables.push(redLineMat);

  for (const iw of innerWallSpecs) {
    const geo = new THREE.BoxGeometry(iw.w, WALL_HEIGHT_M * 0.72, iw.d);
    disposables.push(geo);
    const wall = new THREE.Mesh(geo, wallMat);
    wall.position.set(iw.x, (WALL_HEIGHT_M * 0.72) / 2, iw.z);
    wall.castShadow = castShadows;
    wall.receiveShadow = true;
    wall.name = 'maze_inner_wall';
    root.add(wall);
    wallMeshes.push(wall);

    // Red safety perimeter strip around inner wall
    const pad = 0.08;
    const minX = iw.x - iw.w / 2 - pad;
    const maxX = iw.x + iw.w / 2 + pad;
    const minZ = iw.z - iw.d / 2 - pad;
    const maxZ = iw.z + iw.d / 2 + pad;
    redZones.push({ minX, maxX, minZ, maxZ });

    const stripW = maxX - minX;
    const stripD = maxZ - minZ;
    const lineW = 0.024;
    const parts: Array<[number, number, number, number]> = [
      [iw.x, maxZ, stripW, lineW],
      [iw.x, minZ, stripW, lineW],
      [minX, iw.z, lineW, stripD],
      [maxX, iw.z, lineW, stripD],
    ];
    for (const [px, pz, pw, pd] of parts) {
      const sGeo = new THREE.PlaneGeometry(pw, pd).rotateX(-Math.PI / 2);
      disposables.push(sGeo);
      const sMesh = new THREE.Mesh(sGeo, redLineMat);
      sMesh.position.set(px, 0.0025, pz);
      root.add(sMesh);
    }
  }

  // 3. Perimeter Red Safety Boundary Line (#dc2626) at ±RED_LINE_HALF_M
  const redStripWidth = 0.032;
  const redLength = RED_LINE_HALF_M * 2 + redStripWidth;
  const redBorderSpecs: Array<[number, number, number, number]> = [
    [0, RED_LINE_HALF_M, redLength, redStripWidth],
    [0, -RED_LINE_HALF_M, redLength, redStripWidth],
    [RED_LINE_HALF_M, 0, redStripWidth, redLength],
    [-RED_LINE_HALF_M, 0, redStripWidth, redLength],
  ];
  for (const [rx, rz, rw, rd] of redBorderSpecs) {
    const rGeo = new THREE.PlaneGeometry(rw, rd).rotateX(-Math.PI / 2);
    disposables.push(rGeo);
    const rMesh = new THREE.Mesh(rGeo, redLineMat);
    rMesh.position.set(rx, 0.0025, rz);
    rMesh.name = 'red_boundary_line';
    root.add(rMesh);
  }

  // 4. Four Official tag36h11 AprilTag Signboards (0.15 m x 0.15 m, Draggable)
  const standBaseMat = new THREE.MeshStandardMaterial({
    color: 0x334155,
    roughness: 0.6,
    metalness: 0.45,
  });
  const boardBackMat = new THREE.MeshStandardMaterial({
    color: 0xe2e8f0,
    roughness: 0.75,
    metalness: 0.08,
  });
  const frameEdgeMat = new THREE.MeshStandardMaterial({
    color: 0x1e293b,
    roughness: 0.65,
    metalness: 0.25,
  });
  disposables.push(standBaseMat, boardBackMat, frameEdgeMat);

  // Tag layout matching APRILTAG_TABLE:
  // TAG 0: Trên giữa (+Z), facing -Z (Math.PI)
  // TAG 1: Phải (-X), facing +X (Math.PI / 2)
  // TAG 2: Dưới giữa (-Z), facing +Z (0)
  // TAG 3: Trái (+X, ĐÍCH), facing -X (-Math.PI / 2)
  const tagConfigs: Array<{
    id: number;
    label: string;
    pos: [number, number];
    rotY: number;
  }> = [
    { id: 0, label: 'WP 1', pos: [0.0, 1.46], rotY: Math.PI },
    { id: 1, label: 'WP 2', pos: [-1.42, 0.35], rotY: Math.PI / 2 },
    { id: 2, label: 'WP 3', pos: [0.0, -1.42], rotY: 0 },
    { id: 3, label: 'ĐÍCH', pos: [1.42, -0.18], rotY: -Math.PI / 2 },
  ];

  for (const cfg of tagConfigs) {
    const group = new THREE.Group();
    group.name = `apriltag_board_${cfg.id}`;
    group.position.set(cfg.pos[0], 0, cfg.pos[1]);
    group.rotation.y = cfg.rotY;

    // Weighted stand base sitting flush on floor
    const baseGeo = new THREE.BoxGeometry(0.14, 0.012, 0.08);
    disposables.push(baseGeo);
    const baseMesh = new THREE.Mesh(baseGeo, standBaseMat);
    baseMesh.position.set(0, 0.006, -0.015);
    baseMesh.castShadow = castShadows;
    baseMesh.receiveShadow = true;
    group.add(baseMesh);

    // Support post behind board
    const postGeo = new THREE.CylinderGeometry(0.008, 0.008, 0.14, 12);
    disposables.push(postGeo);
    const postMesh = new THREE.Mesh(postGeo, standBaseMat);
    postMesh.position.set(0, 0.075, -0.018);
    group.add(postMesh);

    // White PVC mounting board (0.185 m wide x 0.21 m tall)
    const boardGeo = new THREE.BoxGeometry(0.185, 0.21, 0.008);
    disposables.push(boardGeo);
    const boardMesh = new THREE.Mesh(boardGeo, boardBackMat);
    boardMesh.position.set(0, 0.115, -0.004);
    boardMesh.castShadow = castShadows;
    boardMesh.receiveShadow = true;
    group.add(boardMesh);

    // Subtle dark bezel border
    const topBarGeo = new THREE.BoxGeometry(0.189, 0.006, 0.01);
    disposables.push(topBarGeo);
    const topBar = new THREE.Mesh(topBarGeo, frameEdgeMat);
    topBar.position.set(0, 0.22, -0.004);
    group.add(topBar);

    // Official tag36h11 front face (exact 0.15 m x 0.15 m) facing +Z in local group coords
    const tagTex = createAprilTagTexture(cfg.id, maxAnisotropy);
    disposables.push(tagTex);
    const faceGeo = new THREE.PlaneGeometry(TAG_SIZE_M, TAG_SIZE_M);
    const faceMat = new THREE.MeshBasicMaterial({
      map: tagTex,
      side: THREE.FrontSide,
    });
    disposables.push(faceGeo, faceMat);
    const tagFaceMesh = new THREE.Mesh(faceGeo, faceMat);
    tagFaceMesh.position.set(0, TAG_CENTER_Y_M + 0.012, 0.0012);
    tagFaceMesh.name = `apriltag_face_${cfg.id}`;
    group.add(tagFaceMesh);

    // Small nameplate below the AprilTag pattern
    const lblTex = createTagLabelTexture(cfg.id, cfg.label);
    disposables.push(lblTex);
    const lblGeo = new THREE.PlaneGeometry(0.16, 0.036);
    const lblMat = new THREE.MeshBasicMaterial({ map: lblTex });
    disposables.push(lblGeo, lblMat);
    const lblMesh = new THREE.Mesh(lblGeo, lblMat);
    lblMesh.position.set(0, 0.03, 0.0012);
    group.add(lblMesh);

    // Invisible generous hit-proxy for effortless mouse dragging
    const hitGeo = new THREE.BoxGeometry(0.24, 0.26, 0.12);
    const hitMat = new THREE.MeshBasicMaterial({ visible: false });
    disposables.push(hitGeo, hitMat);
    const dragHitMesh = new THREE.Mesh(hitGeo, hitMat);
    dragHitMesh.position.set(0, 0.125, 0);
    dragHitMesh.userData.dragType = 'apriltag';
    dragHitMesh.userData.tagId = cfg.id;
    dragHitMesh.userData.dragGroup = group;
    group.add(dragHitMesh);

    root.add(group);
    tagBoards.push({
      tagId: cfg.id,
      label: cfg.label,
      group,
      tagFaceMesh,
      dragHitMesh,
      defaultPos: cfg.pos,
      defaultRotY: cfg.rotY,
    });
  }

  // 5. Realistic Physical Obstacles (Cardboard Crate & Lab Cylinder — Draggable & Addable)
  const crateTex = createCrateTexture();
  const crateMat = new THREE.MeshStandardMaterial({
    map: crateTex,
    roughness: 0.86,
    metalness: 0.04,
  });
  const pylonMat = new THREE.MeshStandardMaterial({
    color: 0x64748b,
    roughness: 0.65,
    metalness: 0.25,
  });
  disposables.push(crateTex, crateMat, pylonMat);

  let obstacleSeq = 0;

  const addPhysicalObstacle = (
    x: number,
    z: number,
    kind: 'box' | 'cylinder' = 'box',
    isDefault = false
  ): MazeObstacle => {
    const id = `maze_obs_${++obstacleSeq}`;
    let mesh: THREE.Mesh;
    let width = 0.26;
    let depth = 0.26;
    let height = 0.28;
    let radius: number | undefined;

    if (kind === 'cylinder') {
      radius = 0.12;
      width = radius * 2;
      depth = radius * 2;
      height = 0.3;
      const geo = new THREE.CylinderGeometry(radius, radius, height, 24);
      mesh = new THREE.Mesh(geo, pylonMat);
    } else {
      const geo = new THREE.BoxGeometry(width, height, depth);
      mesh = new THREE.Mesh(geo, crateMat);
    }

    mesh.position.set(x, height / 2, z);
    mesh.castShadow = castShadows;
    mesh.receiveShadow = true;
    mesh.name = id;
    mesh.userData.dragType = 'obstacle';
    mesh.userData.obstacleId = id;
    mesh.userData.isDefault = isDefault;

    root.add(mesh);

    const obs: MazeObstacle = {
      id,
      kind,
      mesh,
      x,
      z,
      width,
      depth,
      height,
      radius,
      draggable: true,
    };
    obstacles.push(obs);
    return obs;
  };

  // Default 2 realistic corner obstacles (out of nominal TAG 0->1->2->3 corridor, draggable into path anytime)
  const spawnDefaultObstacles = () => {
    addPhysicalObstacle(-1.32, -1.28, 'box', true);
    addPhysicalObstacle(1.3, 1.28, 'cylinder', true);
  };
  spawnDefaultObstacles();

  const removeCustomObstacles = () => {
    for (let i = obstacles.length - 1; i >= 0; i--) {
      const o = obstacles[i];
      root.remove(o.mesh);
      o.mesh.geometry.dispose();
      obstacles.splice(i, 1);
    }
  };

  const resetLayout = () => {
    for (const tb of tagBoards) {
      tb.group.position.set(tb.defaultPos[0], 0, tb.defaultPos[1]);
      tb.group.rotation.y = tb.defaultRotY;
    }
    removeCustomObstacles();
    spawnDefaultObstacles();
  };

  const isOutsideRedLine = (x: number, z: number, margin = 0): boolean => {
    const limit = SAFE_ROBOT_HALF_M - margin;
    if (Math.abs(x) > limit || Math.abs(z) > limit) return true;
    for (const rz of redZones) {
      const rPad = ROBOT_RADIUS_M + margin;
      if (
        x > rz.minX - rPad &&
        x < rz.maxX + rPad &&
        z > rz.minZ - rPad &&
        z < rz.maxZ + rPad
      ) {
        return true;
      }
    }
    return false;
  };

  const clampInsideRedLine = (
    x: number,
    z: number
  ): { x: number; z: number; hitRedLine: boolean } => {
    let fx = x;
    let fz = z;
    let hitRedLine = false;

    if (Math.abs(fx) > SAFE_ROBOT_HALF_M) {
      fx = Math.sign(fx) * SAFE_ROBOT_HALF_M;
      hitRedLine = true;
    }
    if (Math.abs(fz) > SAFE_ROBOT_HALF_M) {
      fz = Math.sign(fz) * SAFE_ROBOT_HALF_M;
      hitRedLine = true;
    }

    // Push out of inner wall red zones
    for (const rz of redZones) {
      const minX = rz.minX - ROBOT_RADIUS_M;
      const maxX = rz.maxX + ROBOT_RADIUS_M;
      const minZ = rz.minZ - ROBOT_RADIUS_M;
      const maxZ = rz.maxZ + ROBOT_RADIUS_M;
      if (fx > minX && fx < maxX && fz > minZ && fz < maxZ) {
        hitRedLine = true;
        const dxMin = Math.abs(fx - minX);
        const dxMax = Math.abs(maxX - fx);
        const dzMin = Math.abs(fz - minZ);
        const dzMax = Math.abs(maxZ - fz);
        const m = Math.min(dxMin, dxMax, dzMin, dzMax);
        if (m === dxMin) fx = minX;
        else if (m === dxMax) fx = maxX;
        else if (m === dzMin) fz = minZ;
        else fz = maxZ;
      }
    }

    return { x: fx, z: fz, hitRedLine };
  };

  const resolveObstacleCollisions = (
    x: number,
    z: number,
    robotRadius = ROBOT_RADIUS_M
  ): { x: number; z: number; collided: boolean } => {
    let fx = x;
    let fz = z;
    let collided = false;

    for (const obs of obstacles) {
      // Sync x/z from mesh in case user dragged it
      obs.x = obs.mesh.position.x;
      obs.z = obs.mesh.position.z;

      if (obs.kind === 'cylinder' && obs.radius) {
        const dx = fx - obs.x;
        const dz = fz - obs.z;
        const minDist = robotRadius + obs.radius;
        const distSq = dx * dx + dz * dz;
        if (distSq < minDist * minDist) {
          collided = true;
          const dist = Math.sqrt(distSq) || 0.001;
          const overlap = minDist - dist;
          fx += (dx / dist) * overlap;
          fz += (dz / dist) * overlap;
        }
      } else {
        const halfW = obs.width / 2;
        const halfD = obs.depth / 2;
        const closestX = Math.max(obs.x - halfW, Math.min(fx, obs.x + halfW));
        const closestZ = Math.max(obs.z - halfD, Math.min(fz, obs.z + halfD));
        const dx = fx - closestX;
        const dz = fz - closestZ;
        const distSq = dx * dx + dz * dz;
        if (distSq < robotRadius * robotRadius) {
          collided = true;
          const dist = Math.sqrt(distSq) || 0.001;
          const overlap = robotRadius - dist;
          fx += (dx / dist) * overlap;
          fz += (dz / dist) * overlap;
        }
      }
    }

    return { x: fx, z: fz, collided };
  };

  return {
    root,
    tagBoards,
    wallMeshes,
    obstacles,
    redZones,
    getOccluders: () => [...wallMeshes, ...obstacles.map((o) => o.mesh)],
    getLidarTargets: () => [...wallMeshes, ...obstacles.map((o) => o.mesh)],
    getDraggables: () => [
      ...tagBoards.map((t) => t.dragHitMesh),
      ...obstacles.map((o) => o.mesh),
    ],
    addPhysicalObstacle: (x, z, kind = 'box') =>
      addPhysicalObstacle(x, z, kind, false),
    removeCustomObstacles,
    resetLayout,
    isOutsideRedLine,
    clampInsideRedLine,
    resolveObstacleCollisions,
    dispose: () => {
      removeCustomObstacles();
      for (const d of disposables) d.dispose();
    },
  };
}
