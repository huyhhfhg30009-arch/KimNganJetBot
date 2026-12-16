import * as THREE from 'three';
import { ARENA_WALL_CENTER, ARENA_WALL_THICKNESS } from './kinematics';

export type WarehouseObstacleKind = 'pallet' | 'barrier' | 'steel_case';

export interface WarehouseArenaHandles {
  envGroup: THREE.Group;
  wallMeshes: THREE.Object3D[];
  wallBounds: Map<THREE.Object3D, THREE.Box3>;
  createObstacleMesh: (
    kind: WarehouseObstacleKind,
    width: number,
    height: number,
    depth: number,
    castShadow: boolean
  ) => THREE.Group;
  dispose: () => void;
}

/** Deterministic PRNG so procedural textures look consistent across reloads. */
function mulberry32(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function makeCanvas(w: number, h: number): [HTMLCanvasElement, CanvasRenderingContext2D] {
  const canvas = document.createElement('canvas');
  canvas.width = w;
  canvas.height = h;
  const ctx = canvas.getContext('2d')!;
  return [canvas, ctx];
}

function configureTex(
  canvas: HTMLCanvasElement,
  repeatX: number,
  repeatY: number,
  anisotropy: number,
  isColor: boolean
): THREE.CanvasTexture {
  const tex = new THREE.CanvasTexture(canvas);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(repeatX, repeatY);
  tex.anisotropy = anisotropy;
  if (isColor) tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

/**
 * Generates matte industrial concrete color + bump + roughness maps
 * with expansion joints, fine aggregate speckle, and light tire scuffs.
 */
function createConcreteTextures(anisotropy: number, repeat: number) {
  const size = 512;
  const rand = mulberry32(101);
  const [cCanvas, cCtx] = makeCanvas(size, size);
  const [bCanvas, bCtx] = makeCanvas(size, size);

  // Base warm-cool troweled industrial concrete
  cCtx.fillStyle = '#5e6267';
  cCtx.fillRect(0, 0, size, size);
  bCtx.fillStyle = '#808080';
  bCtx.fillRect(0, 0, size, size);

  // Broad mottled trowel variation
  for (let i = 0; i < 65; i++) {
    const x = rand() * size;
    const y = rand() * size;
    const r = 30 + rand() * 85;
    const shade = Math.floor(82 + rand() * 28);
    const g = cCtx.createRadialGradient(x, y, 2, x, y, r);
    g.addColorStop(0, `rgba(${shade}, ${shade + 2}, ${shade + 4}, 0.16)`);
    g.addColorStop(1, 'rgba(90,94,99,0)');
    cCtx.fillStyle = g;
    cCtx.fillRect(x - r, y - r, r * 2, r * 2);
  }

  // Fine mineral aggregate & surface pores
  for (let i = 0; i < 5200; i++) {
    const x = Math.floor(rand() * size);
    const y = Math.floor(rand() * size);
    const v = Math.floor(74 + rand() * 44);
    const sz = rand() > 0.85 ? 2 : 1;
    cCtx.fillStyle = `rgba(${v},${v + 1},${v + 2},0.32)`;
    cCtx.fillRect(x, y, sz, sz);
    const bv = Math.floor(96 + rand() * 64);
    bCtx.fillStyle = `rgb(${bv},${bv},${bv})`;
    bCtx.fillRect(x, y, sz, sz);
  }

  // Subtle scuff marks & light scratches
  for (let i = 0; i < 36; i++) {
    const x1 = rand() * size;
    const y1 = rand() * size;
    const len = 18 + rand() * 68;
    const ang = rand() * Math.PI * 2;
    cCtx.strokeStyle = rand() > 0.5 ? 'rgba(42,45,49,0.20)' : 'rgba(138,142,146,0.16)';
    cCtx.lineWidth = 0.8 + rand() * 1.4;
    cCtx.beginPath();
    cCtx.moveTo(x1, y1);
    cCtx.lineTo(x1 + Math.cos(ang) * len, y1 + Math.sin(ang) * len);
    cCtx.stroke();
  }

  // Concrete slab expansion joints (2x2 tiles per texture)
  cCtx.strokeStyle = 'rgba(34, 37, 41, 0.62)';
  cCtx.lineWidth = 3;
  bCtx.strokeStyle = '#323232';
  bCtx.lineWidth = 4;
  for (const pos of [0, size / 2]) {
    cCtx.beginPath();
    cCtx.moveTo(pos, 0);
    cCtx.lineTo(pos, size);
    cCtx.moveTo(0, pos);
    cCtx.lineTo(size, pos);
    cCtx.stroke();

    bCtx.beginPath();
    bCtx.moveTo(pos, 0);
    bCtx.lineTo(pos, size);
    bCtx.moveTo(0, pos);
    bCtx.lineTo(size, pos);
    bCtx.stroke();
  }

  return {
    map: configureTex(cCanvas, repeat, repeat, anisotropy, true),
    bumpMap: configureTex(bCanvas, repeat, repeat, anisotropy, false),
  };
}

/**
 * Generates brushed industrial steel color + bump maps for I-beam perimeter & gunmetal cases.
 */
function createBrushedSteelTextures(
  anisotropy: number,
  baseHex: string,
  streakAlpha = 0.14
) {
  const size = 256;
  const rand = mulberry32(202);
  const [cCanvas, cCtx] = makeCanvas(size, size);
  const [bCanvas, bCtx] = makeCanvas(size, size);

  cCtx.fillStyle = baseHex;
  cCtx.fillRect(0, 0, size, size);
  bCtx.fillStyle = '#808080';
  bCtx.fillRect(0, 0, size, size);

  // Horizontal brushed mill streaks
  for (let i = 0; i < 650; i++) {
    const y = rand() * size;
    const x = rand() * size;
    const w = 24 + rand() * 96;
    const bright = rand() > 0.5;
    cCtx.fillStyle = bright
      ? `rgba(215, 224, 234, ${streakAlpha * 0.7})`
      : `rgba(18, 22, 28, ${streakAlpha})`;
    cCtx.fillRect(x, y, w, 1 + rand() * 1.2);

    const bv = bright ? 150 : 104;
    bCtx.fillStyle = `rgb(${bv},${bv},${bv})`;
    bCtx.fillRect(x, y, w, 1.2);
  }

  // Subtle grime & weld dust mottling
  for (let i = 0; i < 24; i++) {
    const x = rand() * size;
    const y = rand() * size;
    const r = 14 + rand() * 34;
    const g = cCtx.createRadialGradient(x, y, 2, x, y, r);
    g.addColorStop(0, 'rgba(20, 22, 26, 0.16)');
    g.addColorStop(1, 'rgba(20, 22, 26, 0)');
    cCtx.fillStyle = g;
    cCtx.fillRect(x - r, y - r, r * 2, r * 2);
  }

  return {
    map: configureTex(cCanvas, 2, 1, anisotropy, true),
    bumpMap: configureTex(bCanvas, 2, 1, anisotropy, false),
  };
}

/**
 * Generates natural raw pine pallet wood grain color + bump maps.
 */
function createWoodTextures(anisotropy: number) {
  const size = 256;
  const rand = mulberry32(303);
  const [cCanvas, cCtx] = makeCanvas(size, size);
  const [bCanvas, bCtx] = makeCanvas(size, size);

  cCtx.fillStyle = '#a4784d';
  cCtx.fillRect(0, 0, size, size);
  bCtx.fillStyle = '#808080';
  bCtx.fillRect(0, 0, size, size);

  for (let y = 0; y < size; y += 2) {
    const wave = Math.sin(y * 0.08) * 10;
    const v = Math.floor(rand() * 24 - 12);
    cCtx.fillStyle = `rgba(${138 + v}, ${96 + v}, ${58 + v}, 0.45)`;
    cCtx.fillRect(0, y, size, 2);
    const bv = Math.floor(128 + wave + v);
    bCtx.fillStyle = `rgb(${bv},${bv},${bv})`;
    bCtx.fillRect(0, y, size, 2);
  }

  // Darker fiber lines & small wood knots
  for (let i = 0; i < 48; i++) {
    const y = rand() * size;
    cCtx.strokeStyle = 'rgba(72, 46, 24, 0.28)';
    cCtx.lineWidth = 0.8 + rand() * 1.2;
    cCtx.beginPath();
    cCtx.moveTo(0, y);
    cCtx.bezierCurveTo(size * 0.33, y + (rand() - 0.5) * 8, size * 0.66, y + (rand() - 0.5) * 8, size, y);
    cCtx.stroke();
  }

  return {
    map: configureTex(cCanvas, 1, 1, anisotropy, true),
    bumpMap: configureTex(bCanvas, 1, 1, anisotropy, false),
  };
}

/**
 * Generates corrugated kraft cardboard box color + bump textures
 * with flap seam, translucent packing tape, and subtle stencil marks.
 */
function createCardboardTextures(anisotropy: number) {
  const size = 256;
  const rand = mulberry32(404);
  const [cCanvas, cCtx] = makeCanvas(size, size);
  const [bCanvas, bCtx] = makeCanvas(size, size);

  cCtx.fillStyle = '#b48a5a';
  cCtx.fillRect(0, 0, size, size);
  bCtx.fillStyle = '#808080';
  bCtx.fillRect(0, 0, size, size);

  // Kraft paper pulp speckle
  for (let i = 0; i < 2800; i++) {
    const x = rand() * size;
    const y = rand() * size;
    const d = Math.floor((rand() - 0.5) * 28);
    cCtx.fillStyle = `rgba(${162 + d}, ${122 + d}, ${78 + d}, 0.34)`;
    cCtx.fillRect(x, y, 2, 1.5);
    const bv = Math.floor(124 + d * 0.8);
    bCtx.fillStyle = `rgb(${bv},${bv},${bv})`;
    bCtx.fillRect(x, y, 2, 2);
  }

  // Subtle edge wear / crease shadows
  cCtx.strokeStyle = 'rgba(76, 52, 28, 0.34)';
  cCtx.lineWidth = 4;
  cCtx.strokeRect(2, 2, size - 4, size - 4);

  // Center fold seam + translucent tan packing tape strip
  cCtx.fillStyle = 'rgba(202, 168, 118, 0.42)';
  cCtx.fillRect(size / 2 - 16, 0, 32, size);
  cCtx.strokeStyle = 'rgba(72, 48, 24, 0.48)';
  cCtx.lineWidth = 1.6;
  cCtx.beginPath();
  cCtx.moveTo(size / 2, 0);
  cCtx.lineTo(size / 2, size);
  cCtx.stroke();

  bCtx.fillStyle = '#929292';
  bCtx.fillRect(size / 2 - 16, 0, 32, size);
  bCtx.strokeStyle = '#555555';
  bCtx.lineWidth = 2;
  bCtx.beginPath();
  bCtx.moveTo(size / 2, 0);
  bCtx.lineTo(size / 2, size);
  bCtx.stroke();

  // Subtle industrial shipping label & barcode block on corner
  cCtx.fillStyle = 'rgba(235, 228, 214, 0.72)';
  cCtx.fillRect(22, 26, 56, 36);
  cCtx.fillStyle = 'rgba(40, 36, 32, 0.65)';
  cCtx.fillRect(27, 32, 34, 4);
  cCtx.fillRect(27, 40, 44, 2);
  for (let bx = 27; bx < 70; bx += 4) {
    cCtx.fillRect(bx, 47, bx % 8 === 0 ? 2.5 : 1.3, 10);
  }

  return {
    map: configureTex(cCanvas, 1, 1, anisotropy, true),
    bumpMap: configureTex(bCanvas, 1, 1, anisotropy, false),
  };
}

/**
 * Generates weathered yellow-black diagonal hazard stripe texture for Jersey barriers.
 */
function createHazardStripeTextures(anisotropy: number) {
  const size = 256;
  const rand = mulberry32(505);
  const [cCanvas, cCtx] = makeCanvas(size, size);
  const [bCanvas, bCtx] = makeCanvas(size, size);

  cCtx.fillStyle = '#cfa026';
  cCtx.fillRect(0, 0, size, size);
  bCtx.fillStyle = '#808080';
  bCtx.fillRect(0, 0, size, size);

  // Bold diagonal black stripes
  cCtx.fillStyle = '#202226';
  const stripeW = 36;
  for (let i = -size; i < size * 2; i += stripeW * 2) {
    cCtx.beginPath();
    cCtx.moveTo(i, 0);
    cCtx.lineTo(i + stripeW, 0);
    cCtx.lineTo(i + stripeW - size * 0.75, size);
    cCtx.lineTo(i - size * 0.75, size);
    cCtx.closePath();
    cCtx.fill();
  }

  // Concrete scuffing & paint chips so it looks authentically weathered
  for (let i = 0; i < 1600; i++) {
    const x = rand() * size;
    const y = rand() * size;
    const sz = 1 + rand() * 3.5;
    cCtx.fillStyle =
      rand() > 0.45 ? 'rgba(116, 118, 120, 0.36)' : 'rgba(42, 44, 46, 0.28)';
    cCtx.fillRect(x, y, sz, sz);
    const bv = Math.floor(100 + rand() * 55);
    bCtx.fillStyle = `rgb(${bv},${bv},${bv})`;
    bCtx.fillRect(x, y, sz, sz);
  }

  // Horizontal scrape lines
  for (let i = 0; i < 14; i++) {
    const y = rand() * size;
    cCtx.strokeStyle = 'rgba(130, 132, 134, 0.42)';
    cCtx.lineWidth = 1.2 + rand() * 2.4;
    cCtx.beginPath();
    cCtx.moveTo(rand() * size * 0.4, y);
    cCtx.lineTo(size * (0.45 + rand() * 0.55), y + (rand() - 0.5) * 6);
    cCtx.stroke();
  }

  return {
    map: configureTex(cCanvas, 2, 1, anisotropy, true),
    bumpMap: configureTex(bCanvas, 2, 1, anisotropy, false),
  };
}

/**
 * Creates a soft rectangular contact shadow texture placed under obstacles.
 */
function createRectContactShadowTexture(): THREE.CanvasTexture {
  const [canvas, ctx] = makeCanvas(128, 128);
  ctx.clearRect(0, 0, 128, 128);
  const grad = ctx.createRadialGradient(64, 64, 24, 64, 64, 62);
  grad.addColorStop(0, 'rgba(0, 0, 0, 0.62)');
  grad.addColorStop(0.7, 'rgba(0, 0, 0, 0.28)');
  grad.addColorStop(1, 'rgba(0, 0, 0, 0)');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, 128, 128);
  return new THREE.CanvasTexture(canvas);
}

/**
 * Creates a subtle technical floor grid + distance ticks on the arena concrete.
 */
function createArenaGridOverlay(arenaSize: number): THREE.LineSegments {
  const half = arenaSize / 2;
  const positions: number[] = [];
  const colors: number[] = [];

  const majorStep = 2.0;
  const minorStep = 1.0;

  for (let v = -half; v <= half + 1e-4; v += minorStep) {
    const isCenter = Math.abs(v) < 0.01;
    const isMajor = Math.abs(Math.round(v / majorStep) * majorStep - v) < 0.01;
    const c = isCenter ? 0.22 : isMajor ? 0.16 : 0.11;

    // Line along Z
    positions.push(v, 0, -half, v, 0, half);
    colors.push(c, c + 0.01, c + 0.02, c, c + 0.01, c + 0.02);

    // Line along X
    positions.push(-half, 0, v, half, 0, v);
    colors.push(c, c + 0.01, c + 0.02, c, c + 0.01, c + 0.02);
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geo.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3));

  const mat = new THREE.LineBasicMaterial({
    vertexColors: true,
    transparent: true,
    opacity: 0.42,
    depthWrite: false,
  });

  const lines = new THREE.LineSegments(geo, mat);
  lines.position.y = 0.004;
  return lines;
}

/**
 * Builds the complete Industrial Warehouse Arena for Mode 3 (Simulator).
 * All textures, materials, and base geometries are shared for smooth 60 FPS performance.
 */
export function buildWarehouseArena(
  maxAnisotropy: number,
  enableShadows: boolean
): WarehouseArenaHandles {
  const envGroup = new THREE.Group();
  envGroup.name = 'warehouse_environment';
  envGroup.visible = false;

  const disposableTextures: THREE.Texture[] = [];
  const disposableMaterials: THREE.Material[] = [];
  const disposableGeometries: THREE.BufferGeometry[] = [];

  const trackTex = <T extends THREE.Texture>(t: T): T => {
    disposableTextures.push(t);
    return t;
  };
  const trackMat = <T extends THREE.Material>(m: T): T => {
    disposableMaterials.push(m);
    return m;
  };
  const trackGeo = <T extends THREE.BufferGeometry>(g: T): T => {
    disposableGeometries.push(g);
    return g;
  };

  // 1. Shared Procedural PBR Textures & Materials
  const arenaConcreteTex = createConcreteTextures(maxAnisotropy, 7);
  trackTex(arenaConcreteTex.map);
  trackTex(arenaConcreteTex.bumpMap);

  const outerConcreteTex = createConcreteTextures(maxAnisotropy, 20);
  trackTex(outerConcreteTex.map);
  trackTex(outerConcreteTex.bumpMap);

  const steelBeamTex = createBrushedSteelTextures(maxAnisotropy, '#6d737b', 0.14);
  trackTex(steelBeamTex.map);
  trackTex(steelBeamTex.bumpMap);

  const gunmetalTex = createBrushedSteelTextures(maxAnisotropy, '#282d35', 0.18);
  trackTex(gunmetalTex.map);
  trackTex(gunmetalTex.bumpMap);

  const woodTex = createWoodTextures(maxAnisotropy);
  trackTex(woodTex.map);
  trackTex(woodTex.bumpMap);

  const cardboardTex = createCardboardTextures(maxAnisotropy);
  trackTex(cardboardTex.map);
  trackTex(cardboardTex.bumpMap);

  const barrierConcreteTex = createConcreteTextures(maxAnisotropy, 1);
  trackTex(barrierConcreteTex.map);
  trackTex(barrierConcreteTex.bumpMap);

  const hazardTex = createHazardStripeTextures(maxAnisotropy);
  trackTex(hazardTex.map);
  trackTex(hazardTex.bumpMap);

  const contactShadowTex = trackTex(createRectContactShadowTexture());

  const arenaFloorMat = trackMat(
    new THREE.MeshStandardMaterial({
      map: arenaConcreteTex.map,
      bumpMap: arenaConcreteTex.bumpMap,
      bumpScale: 0.018,
      roughness: 0.9,
      metalness: 0.04,
    })
  );

  const outerFloorMat = trackMat(
    new THREE.MeshStandardMaterial({
      map: outerConcreteTex.map,
      bumpMap: outerConcreteTex.bumpMap,
      bumpScale: 0.02,
      color: 0xbac0c8,
      roughness: 0.92,
      metalness: 0.03,
    })
  );

  const steelBeamMat = trackMat(
    new THREE.MeshStandardMaterial({
      map: steelBeamTex.map,
      bumpMap: steelBeamTex.bumpMap,
      bumpScale: 0.014,
      roughness: 0.48,
      metalness: 0.68,
    })
  );

  const darkSteelMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x3b4048,
      roughness: 0.56,
      metalness: 0.62,
    })
  );

  const boltSteelMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x9aa3ae,
      roughness: 0.36,
      metalness: 0.82,
    })
  );

  const warehouseWallMat = trackMat(
    new THREE.MeshStandardMaterial({
      map: outerConcreteTex.map,
      color: 0x9ca2aa,
      roughness: 0.94,
      metalness: 0.02,
    })
  );

  const warehouseColumnMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x2e343c,
      roughness: 0.58,
      metalness: 0.55,
    })
  );

  const woodMat = trackMat(
    new THREE.MeshStandardMaterial({
      map: woodTex.map,
      bumpMap: woodTex.bumpMap,
      bumpScale: 0.02,
      roughness: 0.88,
      metalness: 0.02,
    })
  );

  const cardboardMat = trackMat(
    new THREE.MeshStandardMaterial({
      map: cardboardTex.map,
      bumpMap: cardboardTex.bumpMap,
      bumpScale: 0.014,
      roughness: 0.91,
      metalness: 0.0,
    })
  );

  const cardboardDarkMat = trackMat(
    new THREE.MeshStandardMaterial({
      map: cardboardTex.map,
      bumpMap: cardboardTex.bumpMap,
      bumpScale: 0.014,
      color: 0xe6d7c3,
      roughness: 0.92,
      metalness: 0.0,
    })
  );

  const barrierConcreteMat = trackMat(
    new THREE.MeshStandardMaterial({
      map: barrierConcreteTex.map,
      bumpMap: barrierConcreteTex.bumpMap,
      bumpScale: 0.024,
      color: 0xc2c5c9,
      roughness: 0.92,
      metalness: 0.02,
    })
  );

  const hazardMat = trackMat(
    new THREE.MeshStandardMaterial({
      map: hazardTex.map,
      bumpMap: hazardTex.bumpMap,
      bumpScale: 0.016,
      roughness: 0.82,
      metalness: 0.04,
    })
  );

  const gunmetalMat = trackMat(
    new THREE.MeshStandardMaterial({
      map: gunmetalTex.map,
      bumpMap: gunmetalTex.bumpMap,
      bumpScale: 0.016,
      roughness: 0.52,
      metalness: 0.68,
    })
  );

  const gunmetalTrimMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x1c2026,
      roughness: 0.62,
      metalness: 0.45,
    })
  );

  const contactShadowMat = trackMat(
    new THREE.MeshBasicMaterial({
      map: contactShadowTex,
      transparent: true,
      depthWrite: false,
      opacity: 0.78,
    })
  );

  const unitBoxGeo = trackGeo(new THREE.BoxGeometry(1, 1, 1));
  const unitPlaneGeo = trackGeo(new THREE.PlaneGeometry(1, 1).rotateX(-Math.PI / 2));
  const boltGeo = trackGeo(new THREE.CylinderGeometry(0.036, 0.036, 0.03, 6));
  const hookGeo = trackGeo(new THREE.TorusGeometry(0.085, 0.018, 8, 16, Math.PI));

  // 2. Concrete Arena Floor + Extended Warehouse Floor + Technical Grid
  const arenaInnerSize = ARENA_WALL_CENTER * 2;
  const arenaFloor = new THREE.Mesh(
    trackGeo(new THREE.PlaneGeometry(arenaInnerSize, arenaInnerSize).rotateX(-Math.PI / 2)),
    arenaFloorMat
  );
  arenaFloor.position.y = -0.002;
  arenaFloor.receiveShadow = true;
  envGroup.add(arenaFloor);

  const outerFloor = new THREE.Mesh(
    trackGeo(new THREE.PlaneGeometry(92, 92).rotateX(-Math.PI / 2)),
    outerFloorMat
  );
  outerFloor.position.y = -0.012;
  outerFloor.receiveShadow = true;
  envGroup.add(outerFloor);

  const gridOverlay = createArenaGridOverlay(arenaInnerSize - ARENA_WALL_THICKNESS);
  trackGeo(gridOverlay.geometry);
  trackMat(gridOverlay.material as THREE.Material);
  envGroup.add(gridOverlay);

  // 3. Steel I-Beam / U-Channel Arena Perimeter Walls + Bolted Corner Gussets
  const wallMeshes: THREE.Object3D[] = [];
  const wallBounds = new Map<THREE.Object3D, THREE.Box3>();
  const wallHeight = 0.9;
  const thickness = ARENA_WALL_THICKNESS;
  const wallLength = arenaInnerSize;

  const buildSteelPerimeterBeam = (
    wx: number,
    wz: number,
    ww: number,
    wd: number
  ): THREE.Group => {
    const group = new THREE.Group();
    group.name = 'arena_wall';
    group.position.set(wx, 0, wz);

    const alongX = ww >= wd;
    const len = alongX ? ww : wd;
    const flangeH = 0.095;
    const webThick = thickness * 0.48;

    // Top flange
    const topFlange = new THREE.Mesh(unitBoxGeo, steelBeamMat);
    topFlange.scale.set(alongX ? len : thickness, flangeH, alongX ? thickness : len);
    topFlange.position.y = wallHeight - flangeH / 2;
    topFlange.castShadow = enableShadows;
    topFlange.receiveShadow = true;
    group.add(topFlange);

    // Bottom flange firmly seated on concrete
    const botFlange = new THREE.Mesh(unitBoxGeo, steelBeamMat);
    botFlange.scale.set(
      alongX ? len : thickness * 1.16,
      flangeH * 1.1,
      alongX ? thickness * 1.16 : len
    );
    botFlange.position.y = (flangeH * 1.1) / 2;
    botFlange.receiveShadow = true;
    group.add(botFlange);

    // Recessed center web
    const webH = wallHeight - flangeH * 2.05;
    const web = new THREE.Mesh(unitBoxGeo, darkSteelMat);
    web.scale.set(alongX ? len : webThick, webH, alongX ? webThick : len);
    web.position.y = flangeH * 1.1 + webH / 2;
    web.castShadow = enableShadows;
    web.receiveShadow = true;
    group.add(web);

    // Vertical stiffener ribs along the steel beam
    const ribCount = 7;
    for (let i = 1; i < ribCount; i++) {
      const offset = -len / 2 + (len * i) / ribCount;
      const rib = new THREE.Mesh(unitBoxGeo, steelBeamMat);
      rib.scale.set(
        alongX ? 0.06 : thickness * 0.96,
        webH,
        alongX ? thickness * 0.96 : 0.06
      );
      rib.position.set(alongX ? offset : 0, flangeH * 1.1 + webH / 2, alongX ? 0 : offset);
      rib.receiveShadow = true;
      group.add(rib);
    }

    // Ground contact shadow strip along base of wall
    const wallShadow = new THREE.Mesh(unitPlaneGeo, contactShadowMat);
    wallShadow.scale.set(alongX ? len + 0.4 : thickness + 0.75, 1, alongX ? thickness + 0.75 : len + 0.4);
    wallShadow.position.y = 0.002;
    group.add(wallShadow);

    return group;
  };

  const wallSpecs: Array<[number, number, number, number]> = [
    [0, ARENA_WALL_CENTER, wallLength, thickness],
    [0, -ARENA_WALL_CENTER, wallLength, thickness],
    [ARENA_WALL_CENTER, 0, thickness, wallLength],
    [-ARENA_WALL_CENTER, 0, thickness, wallLength],
  ];

  for (const [wx, wz, ww, wd] of wallSpecs) {
    const beam = buildSteelPerimeterBeam(wx, wz, ww, wd);
    envGroup.add(beam);
    wallMeshes.push(beam);
    // Exact axis-aligned collision/LiDAR box matching ARENA_WALL_CENTER & ARENA_WALL_THICKNESS
    wallBounds.set(
      beam,
      new THREE.Box3(
        new THREE.Vector3(wx - ww / 2, 0, wz - wd / 2),
        new THREE.Vector3(wx + ww / 2, wallHeight, wz + wd / 2)
      )
    );
  }

  // Heavy bolted corner gussets at all 4 corners of the perimeter frame
  const cornerPostSize = thickness * 1.55;
  for (const sx of [-1, 1]) {
    for (const sz of [-1, 1]) {
      const cx = sx * ARENA_WALL_CENTER;
      const cz = sz * ARENA_WALL_CENTER;
      const cornerPost = new THREE.Mesh(unitBoxGeo, steelBeamMat);
      cornerPost.scale.set(cornerPostSize, wallHeight + 0.04, cornerPostSize);
      cornerPost.position.set(cx, (wallHeight + 0.04) / 2, cz);
      cornerPost.castShadow = enableShadows;
      cornerPost.receiveShadow = true;
      envGroup.add(cornerPost);

      // Top corner plate with 4 hex bolts
      for (const bx of [-0.14, 0.14]) {
        for (const bz of [-0.14, 0.14]) {
          const bolt = new THREE.Mesh(boltGeo, boltSteelMat);
          bolt.position.set(cx + bx, wallHeight + 0.052, cz + bz);
          envGroup.add(bolt);
        }
      }
    }
  }

  // 4. Outer Warehouse Architecture (Concrete Perimeter Walls, Steel H-Columns, Diagonal Bracing)
  const roomHalf = 34;
  const roomHeight = 14;
  const backWallGeo = trackGeo(new THREE.BoxGeometry(roomHalf * 2, roomHeight, 0.6));
  const sideWallGeo = trackGeo(new THREE.BoxGeometry(0.6, roomHeight, roomHalf * 2));

  const northWall = new THREE.Mesh(backWallGeo, warehouseWallMat);
  northWall.position.set(0, roomHeight / 2, roomHalf);
  envGroup.add(northWall);

  const southWall = new THREE.Mesh(backWallGeo, warehouseWallMat);
  southWall.position.set(0, roomHeight / 2, -roomHalf);
  envGroup.add(southWall);

  const eastWall = new THREE.Mesh(sideWallGeo, warehouseWallMat);
  eastWall.position.set(roomHalf, roomHeight / 2, 0);
  envGroup.add(eastWall);

  const westWall = new THREE.Mesh(sideWallGeo, warehouseWallMat);
  westWall.position.set(-roomHalf, roomHeight / 2, 0);
  envGroup.add(westWall);

  // Structural steel H-columns around warehouse perimeter & outer bays
  const colPositions: Array<[number, number]> = [
    [-26, -26],
    [0, -26],
    [26, -26],
    [-26, 26],
    [0, 26],
    [26, 26],
    [-26, 0],
    [26, 0],
  ];
  for (const [cx, cz] of colPositions) {
    const col = new THREE.Mesh(unitBoxGeo, warehouseColumnMat);
    col.scale.set(0.95, roomHeight, 0.95);
    col.position.set(cx, roomHeight / 2, cz);
    col.receiveShadow = true;
    envGroup.add(col);

    // Concrete pedestal base around steel column
    const plinth = new THREE.Mesh(unitBoxGeo, barrierConcreteMat);
    plinth.scale.set(1.45, 0.45, 1.45);
    plinth.position.set(cx, 0.225, cz);
    plinth.receiveShadow = true;
    envGroup.add(plinth);
  }

  // Diagonal structural cross-bracing beams on outer warehouse walls (visual depth in CAM 1 & CAM 3)
  const braceLen = 27.5;
  const braceGeo = trackGeo(new THREE.BoxGeometry(braceLen, 0.24, 0.24));
  const addWallBrace = (x: number, y: number, z: number, rotY: number, rotZ: number) => {
    const b = new THREE.Mesh(braceGeo, warehouseColumnMat);
    b.position.set(x, y, z);
    b.rotation.set(0, rotY, rotZ);
    envGroup.add(b);
  };
  addWallBrace(-13, 6.2, 33.4, 0, 0.42);
  addWallBrace(13, 6.2, 33.4, 0, -0.42);
  addWallBrace(-13, 6.2, -33.4, 0, -0.42);
  addWallBrace(13, 6.2, -33.4, 0, 0.42);
  addWallBrace(33.4, 6.2, -13, Math.PI / 2, 0.42);
  addWallBrace(33.4, 6.2, 13, Math.PI / 2, -0.42);
  addWallBrace(-33.4, 6.2, -13, Math.PI / 2, -0.42);
  addWallBrace(-33.4, 6.2, 13, Math.PI / 2, 0.42);

  // 5. Industrial Warehouse Obstacle Factories (strictly matching physical width x height x depth)
  const createPalletObstacle = (
    width: number,
    height: number,
    depth: number,
    castShadow: boolean
  ): THREE.Group => {
    const g = new THREE.Group();

    // Soft contact shadow under pallet
    const sh = new THREE.Mesh(unitPlaneGeo, contactShadowMat);
    sh.scale.set(width * 1.18, 1, depth * 1.18);
    sh.position.y = 0.005;
    g.add(sh);

    // Wooden pallet base (open forklift clearance underneath)
    const palletH = Math.min(0.24, height * 0.2);
    const slatH = 0.038;
    const stringerH = palletH - slatH * 2;
    const stringerW = Math.min(0.11, width * 0.09);

    // 3 longitudinal runners (stringers)
    for (const sx of [-width / 2 + stringerW / 2 + 0.02, 0, width / 2 - stringerW / 2 - 0.02]) {
      const runner = new THREE.Mesh(unitBoxGeo, woodMat);
      runner.scale.set(stringerW, stringerH, depth * 0.96);
      runner.position.set(sx, slatH + stringerH / 2, 0);
      runner.castShadow = castShadow;
      runner.receiveShadow = true;
      g.add(runner);
    }

    // 3 bottom base boards
    for (const bz of [-depth * 0.41, 0, depth * 0.41]) {
      const bBoard = new THREE.Mesh(unitBoxGeo, woodMat);
      bBoard.scale.set(width, slatH, depth * 0.14);
      bBoard.position.set(0, slatH / 2, bz);
      bBoard.receiveShadow = true;
      g.add(bBoard);
    }

    // 5 top deck slats
    const topSlats = 5;
    for (let i = 0; i < topSlats; i++) {
      const z = -depth * 0.42 + (depth * 0.84 * i) / (topSlats - 1);
      const slat = new THREE.Mesh(unitBoxGeo, woodMat);
      slat.scale.set(width, slatH, depth * 0.145);
      slat.position.set(0, palletH - slatH / 2, z);
      slat.castShadow = castShadow;
      slat.receiveShadow = true;
      g.add(slat);
    }

    // Stacked matte cardboard cartons staying strictly inside width x depth x height
    const availH = height - palletH;
    const tier1H = availH * 0.56;
    const tier2H = availH - tier1H;

    // Lower tier: 2 side-by-side main boxes
    const box1W = width * 0.47;
    const box1D = depth * 0.92;
    const leftBox = new THREE.Mesh(unitBoxGeo, cardboardMat);
    leftBox.scale.set(box1W, tier1H, box1D);
    leftBox.position.set(-width * 0.24, palletH + tier1H / 2, 0);
    leftBox.castShadow = castShadow;
    leftBox.receiveShadow = true;
    g.add(leftBox);

    const rightBox = new THREE.Mesh(unitBoxGeo, cardboardDarkMat);
    rightBox.scale.set(box1W * 0.96, tier1H * 0.96, box1D * 0.94);
    rightBox.position.set(width * 0.24, palletH + (tier1H * 0.96) / 2, 0.01);
    rightBox.rotation.y = 0.025;
    rightBox.castShadow = castShadow;
    rightBox.receiveShadow = true;
    g.add(rightBox);

    // Upper tier: 2 slightly offset cartons reaching exact top height
    const topLeft = new THREE.Mesh(unitBoxGeo, cardboardDarkMat);
    topLeft.scale.set(width * 0.44, tier2H, depth * 0.72);
    topLeft.position.set(-width * 0.22, palletH + tier1H + tier2H / 2, -depth * 0.06);
    topLeft.rotation.y = -0.03;
    topLeft.castShadow = castShadow;
    topLeft.receiveShadow = true;
    g.add(topLeft);

    const topRight = new THREE.Mesh(unitBoxGeo, cardboardMat);
    topRight.scale.set(width * 0.38, tier2H * 0.78, depth * 0.62);
    topRight.position.set(width * 0.22, palletH + tier1H * 0.96 + (tier2H * 0.78) / 2, depth * 0.08);
    topRight.rotation.y = 0.04;
    topRight.castShadow = castShadow;
    topRight.receiveShadow = true;
    g.add(topRight);

    return g;
  };

  const createBarrierObstacle = (
    width: number,
    height: number,
    depth: number,
    castShadow: boolean
  ): THREE.Group => {
    const g = new THREE.Group();

    const sh = new THREE.Mesh(unitPlaneGeo, contactShadowMat);
    sh.scale.set(width * 1.15, 1, depth * 1.24);
    sh.position.y = 0.005;
    g.add(sh);

    // Orient barrier profile along its longer horizontal dimension
    const alongX = width >= depth;
    const len = alongX ? width : depth;
    const baseW = alongX ? depth : width;
    const bodyH = height - 0.08; // reserve 0.08 for top steel lifting hooks

    const halfB = baseW / 2;
    const shape = new THREE.Shape();
    shape.moveTo(-halfB, 0);
    shape.lineTo(halfB, 0);
    shape.lineTo(halfB, bodyH * 0.18);
    shape.lineTo(halfB * 0.56, bodyH * 0.42);
    shape.lineTo(halfB * 0.38, bodyH);
    shape.lineTo(-halfB * 0.38, bodyH);
    shape.lineTo(-halfB * 0.56, bodyH * 0.42);
    shape.lineTo(-halfB, bodyH * 0.18);
    shape.closePath();

    const extGeo = trackGeo(
      new THREE.ExtrudeGeometry(shape, {
        depth: len,
        bevelEnabled: true,
        bevelThickness: 0.02,
        bevelSize: 0.015,
        bevelSegments: 2,
      })
    );
    extGeo.translate(0, 0, -len / 2);

    const body = new THREE.Mesh(extGeo, barrierConcreteMat);
    if (alongX) body.rotation.y = Math.PI / 2;
    body.castShadow = castShadow;
    body.receiveShadow = true;
    g.add(body);

    // Angled yellow-black hazard warning panels on both front & back upper slopes
    const panelH = bodyH * 0.42;
    const panelY = bodyH * 0.67;
    const panelOffset = halfB * 0.48;
    const panelLen = len * 0.92;

    for (const side of [-1, 1]) {
      const hazardPanel = new THREE.Mesh(unitBoxGeo, hazardMat);
      if (alongX) {
        hazardPanel.scale.set(panelLen, panelH, 0.03);
        hazardPanel.position.set(0, panelY, side * panelOffset);
        hazardPanel.rotation.x = side * -0.14;
      } else {
        hazardPanel.scale.set(0.03, panelH, panelLen);
        hazardPanel.position.set(side * panelOffset, panelY, 0);
        hazardPanel.rotation.z = side * 0.14;
      }
      hazardPanel.receiveShadow = true;
      g.add(hazardPanel);
    }

    // 2 Steel lifting hooks on top ridge
    for (const frac of [-0.28, 0.28]) {
      const hook = new THREE.Mesh(hookGeo, darkSteelMat);
      if (alongX) {
        hook.position.set(len * frac, bodyH - 0.01, 0);
      } else {
        hook.position.set(0, bodyH - 0.01, len * frac);
        hook.rotation.y = Math.PI / 2;
      }
      hook.castShadow = castShadow;
      g.add(hook);
    }

    return g;
  };

  const createSteelCaseObstacle = (
    width: number,
    height: number,
    depth: number,
    castShadow: boolean
  ): THREE.Group => {
    const g = new THREE.Group();

    const sh = new THREE.Mesh(unitPlaneGeo, contactShadowMat);
    sh.scale.set(width * 1.16, 1, depth * 1.16);
    sh.position.y = 0.005;
    g.add(sh);

    const footH = 0.06;
    const lidH = Math.min(0.2, height * 0.16);
    const bodyH = height - footH - lidH;

    // 4 heavy rubber base feet resting solidly on y = 0
    for (const fx of [-width * 0.4, width * 0.4]) {
      for (const fz of [-depth * 0.4, depth * 0.4]) {
        const foot = new THREE.Mesh(unitBoxGeo, gunmetalTrimMat);
        foot.scale.set(width * 0.16, footH, depth * 0.16);
        foot.position.set(fx, footH / 2, fz);
        foot.receiveShadow = true;
        g.add(foot);
      }
    }

    // Main gunmetal steel enclosure
    const body = new THREE.Mesh(unitBoxGeo, gunmetalMat);
    body.scale.set(width * 0.96, bodyH, depth * 0.96);
    body.position.y = footH + bodyH / 2;
    body.castShadow = castShadow;
    body.receiveShadow = true;
    g.add(body);

    // Overhanging reinforced lid
    const lid = new THREE.Mesh(unitBoxGeo, gunmetalMat);
    lid.scale.set(width, lidH, depth);
    lid.position.y = footH + bodyH + lidH / 2;
    lid.castShadow = castShadow;
    lid.receiveShadow = true;
    g.add(lid);

    // Lid gasket rim
    const gasket = new THREE.Mesh(unitBoxGeo, gunmetalTrimMat);
    gasket.scale.set(width * 0.99, 0.03, depth * 0.99);
    gasket.position.y = footH + bodyH;
    g.add(gasket);

    // Horizontal stamped reinforcement ribs on front/back and sides
    for (const rFrac of [0.3, 0.65]) {
      const ry = footH + bodyH * rFrac;
      const ribFB = new THREE.Mesh(unitBoxGeo, gunmetalTrimMat);
      ribFB.scale.set(width * 0.88, 0.055, depth * 0.995);
      ribFB.position.y = ry;
      g.add(ribFB);

      const ribLR = new THREE.Mesh(unitBoxGeo, gunmetalTrimMat);
      ribLR.scale.set(width * 0.995, 0.055, depth * 0.88);
      ribLR.position.y = ry;
      g.add(ribLR);
    }

    // 4 Corner armored bumpers
    for (const cx of [-width * 0.46, width * 0.46]) {
      for (const cz of [-depth * 0.46, depth * 0.46]) {
        const corner = new THREE.Mesh(unitBoxGeo, gunmetalTrimMat);
        corner.scale.set(0.11, height - footH, 0.11);
        corner.position.set(cx, footH + (height - footH) / 2, cz);
        g.add(corner);
      }
    }

    // Metallic butterfly latches on front & back
    const latchY = footH + bodyH - 0.04;
    for (const side of [-1, 1]) {
      for (const lx of [-width * 0.26, width * 0.26]) {
        const latch = new THREE.Mesh(unitBoxGeo, boltSteelMat);
        latch.scale.set(0.12, 0.18, 0.045);
        latch.position.set(lx, latchY, side * (depth * 0.495));
        g.add(latch);
      }
    }

    // Side metallic carry handles
    const handleY = footH + bodyH * 0.52;
    for (const side of [-1, 1]) {
      const handlePlate = new THREE.Mesh(unitBoxGeo, gunmetalTrimMat);
      handlePlate.scale.set(0.04, 0.22, depth * 0.34);
      handlePlate.position.set(side * (width * 0.495), handleY, 0);
      g.add(handlePlate);

      const handleBar = new THREE.Mesh(unitBoxGeo, boltSteelMat);
      handleBar.scale.set(0.06, 0.038, depth * 0.26);
      handleBar.position.set(side * (width * 0.505), handleY - 0.05, 0);
      g.add(handleBar);
    }

    return g;
  };

  const createObstacleMesh = (
    kind: WarehouseObstacleKind,
    width: number,
    height: number,
    depth: number,
    castShadow: boolean
  ): THREE.Group => {
    if (kind === 'pallet') {
      return createPalletObstacle(width, height, depth, castShadow);
    }
    if (kind === 'barrier') {
      return createBarrierObstacle(width, height, depth, castShadow);
    }
    return createSteelCaseObstacle(width, height, depth, castShadow);
  };

  const dispose = () => {
    for (const g of disposableGeometries) g.dispose();
    for (const m of disposableMaterials) m.dispose();
    for (const t of disposableTextures) t.dispose();
  };

  return {
    envGroup,
    wallMeshes,
    wallBounds,
    createObstacleMesh,
    dispose,
  };
}
