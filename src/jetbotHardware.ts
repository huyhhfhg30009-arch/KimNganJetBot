import * as THREE from 'three';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

// Batch only rigid details with the same parent so the assembly and moving parts stay independent.
export function hardware(parent: THREE.Object3D) {
  const batches = new Map<THREE.Material, THREE.BufferGeometry[]>();
  function add(material: THREE.Material, geo: THREE.BufferGeometry, x: number, y: number, z: number) {
    const parts = batches.get(material) ?? [];
    parts.push(geo.translate(x, y, z));
    batches.set(material, parts);
  }
  function box(mat: THREE.Material, x: number, y: number, z: number, w: number, h: number, d: number) {
    add(mat, new THREE.BoxGeometry(w, h, d), x, y, z);
  }
  function screw(x: number, y: number, z: number, metal: THREE.Material, slot: THREE.Material) {
    add(metal, new THREE.CylinderGeometry(0.018, 0.022, 0.009, 16), x, y, z);
    box(slot, x, y + 0.005, z, 0.024, 0.0015, 0.005);
    box(slot, x, y + 0.005, z, 0.005, 0.0015, 0.024);
  }
  function finish() {
    for (const [material, parts] of batches) {
      const mesh = new THREE.Mesh(mergeGeometries(parts), material);
      mesh.name = parent.name + '_hardware';
      parent.add(mesh);
      for (const part of parts) part.dispose();
    }
    batches.clear();
  }
  return { add, box, screw, finish };
}

export function fanHousingGeometry() {
  const frame = new THREE.Shape();
  frame.moveTo(-0.21, -0.21);
  frame.lineTo(0.21, -0.21);
  frame.lineTo(0.21, 0.21);
  frame.lineTo(-0.21, 0.21);
  frame.closePath();
  const intake = new THREE.Path();
  intake.absarc(0, 0, 0.19, 0, Math.PI * 2, true);
  frame.holes.push(intake);
  return new THREE.ExtrudeGeometry(frame, {
    depth: 0.08, bevelThickness: 0.004, bevelSize: 0.003, bevelSegments: 2, curveSegments: 26,
  }).translate(0, 0, -0.04).rotateX(-Math.PI / 2);
}

export function fanBladeGeometry() {
  const blade = new THREE.Shape();
  blade.moveTo(0.073, -0.02);
  blade.bezierCurveTo(0.113, -0.025, 0.155, -0.003, 0.178, 0.026);
  blade.quadraticCurveTo(0.177, 0.045, 0.16, 0.075);
  blade.quadraticCurveTo(0.126, 0.029, 0.073, 0.02);
  blade.closePath();
  return new THREE.ExtrudeGeometry(blade, { depth: 0.006, bevelEnabled: false, curveSegments: 8 })
    .rotateX(-Math.PI / 2 + 0.36);
}

export function lidarSupportGeometry() {
  const plate = new THREE.Shape();
  // Local +Y maps to robot +Z. The intake opens towards the port side of the deck.
  plate.moveTo(-0.53, -0.49);
  plate.lineTo(0.53, -0.49);
  plate.lineTo(0.53, 0.49);
  plate.lineTo(-0.53, 0.49);
  plate.lineTo(-0.53, 0.255);
  plate.lineTo(0.317, 0.255);
  plate.lineTo(0.317, -0.195);
  plate.lineTo(-0.53, -0.195);
  plate.closePath();
  return new THREE.ExtrudeGeometry(plate, {
    depth: 0.021, bevelThickness: 0.002, bevelSize: 0.002, bevelSegments: 1,
  }).translate(0, 0, -0.0105).rotateX(Math.PI / 2);
}

export function addBoardDetails(
  parent: THREE.Group, board: THREE.Mesh<THREE.BoxGeometry>,
  metal: THREE.Material, plastic: THREE.Material, gold: THREE.Material, connector: THREE.Material
) {
  const { width, height, depth: boardDepth } = board.geometry.parameters;
  const halfWidth = width / 2;
  const y = board.position.y + height / 2;
  const zCenter = board.position.z;
  const canvas = document.createElement('canvas');
  canvas.width = 1024;
  canvas.height = 896;
  const ctx = canvas.getContext('2d')!;
  ctx.fillStyle = '#121519';
  ctx.fillRect(0, 0, canvas.width, canvas.height);
  ctx.strokeStyle = '#242a2b';
  ctx.lineWidth = 2;
  for (const direction of [-1, 1]) {
    ctx.save();
    ctx.translate(512, 448);
    ctx.scale(direction, 1);
    for (let i = 0; i < 24; i++) {
      const x = 268 + 7 * i;
      ctx.beginPath();
      ctx.moveTo(x, -400);
      ctx.lineTo(x, -190 + 10 * i);
      ctx.lineTo(x - 86, -104 + 10 * i);
      ctx.lineTo(x - 86, 265 + 4 * i);
      ctx.lineTo(x - 41, 310 + 4 * i);
      ctx.stroke();
      ctx.fillStyle = '#91774c';
      ctx.fillRect(x - 44, 307 + 4 * i, 6, 6);
    }
    ctx.restore();
  }
  ctx.fillStyle = '#c8d1ce';
  ctx.font = 'bold 14px monospace';
  ctx.textAlign = 'center';
  for (const x of [86, 938]) {
    for (let row = 0; row < 4; row++) {
      const py = 448 + (0.23 - row * 0.16) * canvas.height / boardDepth;
      ctx.fillText('R' + (row + 1), x, py);
      ctx.strokeStyle = '#8d9797';
      ctx.strokeRect(x < 512 ? 12 : 949, py - 17, 59, 0.073 * canvas.height / boardDepth + 34);
    }
  }
  const map = new THREE.CanvasTexture(canvas);
  map.colorSpace = THREE.SRGBColorSpace;
  map.anisotropy = 4;
  const mask = new THREE.Mesh(
    new THREE.PlaneGeometry(halfWidth * 2 - 0.003, boardDepth - 0.003),
    new THREE.MeshStandardMaterial({ map, roughness: 0.65, metalness: 0.13 })
  );
  mask.rotation.x = -Math.PI / 2;
  mask.position.set(0, y + 0.0004, zCenter);
  parent.add(mask);

  const parts = hardware(parent);
  const edge = halfWidth - 0.038;
  for (const side of [-1, 1]) {
    const x = side * edge;
    for (let row = 0; row < 4; row++) {
      const z = zCenter + 0.23 - row * 0.16;
      for (let i = 0; i < 4; i++) {
        const padZ = z + i * 0.024;
        parts.box(metal, x, y + 0.005, padZ, 0.037, 0.009, 0.015);
        parts.box(plastic, x, y + 0.007, padZ, 0.022, 0.011, 0.016);
      }
      parts.add(gold, new THREE.CylinderGeometry(0.009, 0.009, 0.003, 10), x, y + 0.002, z - 0.031);
    }
  }
  const front = zCenter + 0.36;
  for (const x of [-0.225, 0.225]) {
    parts.box(plastic, x, y + 0.016, front, 0.102, 0.03, 0.073);
    for (let pin = 0; pin < 6; pin++) {
      parts.box(metal, x - 0.04 + pin * 0.016, y + 0.006, front, 0.008, 0.01, 0.106);
    }
    parts.add(metal, new THREE.CylinderGeometry(0.032, 0.032, 0.052, 16), x * 1.46, y + 0.026, front - 0.068);
    parts.box(plastic, x * 1.46, y + 0.053, front - 0.068, 0.046, 0.002, 0.005);
  }
  parts.box(connector, 0, y + 0.018, front, 0.19, 0.036, 0.049);
  parts.box(plastic, 0, y + 0.037, front, 0.169, 0.006, 0.026);
  for (let pin = 0; pin < 15; pin++) {
    parts.box(gold, (pin - 7) * 0.011, y + 0.007, front + 0.031, 0.006, 0.012, 0.024);
  }
  parts.finish();
}
