import * as THREE from 'three';

type Disposable = { dispose(): void };

function texture(
  width: number,
  height: number,
  fallback: [number, number, number],
  draw: (ctx: CanvasRenderingContext2D) => void
): THREE.Texture {
  const canvas = typeof document === 'undefined' ? null : document.createElement('canvas');
  let map: THREE.Texture;
  if (canvas) {
    canvas.width = width;
    canvas.height = height;
    draw(canvas.getContext('2d')!);
    map = new THREE.CanvasTexture(canvas);
  } else {
    map = new THREE.DataTexture(new Uint8Array([...fallback, 255]), 1, 1);
  }
  map.colorSpace = THREE.SRGBColorSpace;
  map.needsUpdate = true;
  return map;
}

function seededRandom(seed: number): () => number {
  return () => {
    seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
    return seed / 4294967296;
  };
}

export function createIndustrialFloorTexture(tileCount: number, anisotropy: number): THREE.Texture {
  const size = 1024;
  const tile = size / tileCount;
  const map = texture(size, size, [45, 54, 63], ctx => {
    const random = seededRandom(28);
    for (let z = 0; z < tileCount; z++) {
      for (let x = 0; x < tileCount; x++) {
        const shade = 34 + Math.floor(random() * 12);
        ctx.fillStyle = '#141b21';
        ctx.fillRect(x * tile, z * tile, tile, tile);
        ctx.fillStyle = `rgb(${shade},${shade + 9},${shade + 15})`;
        ctx.fillRect(x * tile + 1, z * tile + 1, tile - 2, tile - 2);
        ctx.fillStyle = 'rgba(133,153,160,0.22)';
        ctx.fillRect(x * tile + 1, z * tile + 1, tile - 2, 1);
      }
    }

    for (let i = 0; i < 11500; i++) {
      ctx.fillStyle = random() < 0.54 ? 'rgba(170,190,201,0.07)' : 'rgba(7,12,16,0.12)';
      ctx.fillRect(random() * size, random() * size, 1 + random() * 3, 1 + random());
    }

    for (let i = 0; i < 120; i++) {
      const x = random() * size;
      const y = random() * size;
      const radius = 12 + random() * 35;
      const wear = ctx.createRadialGradient(x, y, 1, x, y, radius);
      wear.addColorStop(0, i % 3 ? 'rgba(151,177,187,0.10)' : 'rgba(4,7,10,0.23)');
      wear.addColorStop(1, 'rgba(0,0,0,0)');
      ctx.fillStyle = wear;
      ctx.fillRect(x - radius, y - radius, radius * 2, radius * 2);

      ctx.beginPath();
      ctx.moveTo(x, y);
      ctx.lineTo(x + 12 + random() * 25, y - random() * 19);
      ctx.lineTo(x + 29 + random() * 21, y - random() * 31);
      ctx.strokeStyle = 'rgba(154,178,185,0.13)';
      ctx.lineWidth = 1;
      ctx.stroke();
    }

    // Soft pools below the wall-mounted lamps, baked into the concrete.
    for (const offset of [0.17, 0.5, 0.83]) {
      for (const [x, y, ratio] of [
        [size * offset, size * 0.09, 0.6],
        [size * 0.075, size * offset, 1.6],
        [size * 0.925, size * offset, 1.6],
      ]) {
        ctx.save();
        ctx.translate(x, y);
        ctx.scale(1, ratio);
        const sheen = ctx.createRadialGradient(0, 0, 0, 0, 0, 102);
        sheen.addColorStop(0, 'rgba(174,205,224,0.23)');
        sheen.addColorStop(0.48, 'rgba(132,158,172,0.08)');
        sheen.addColorStop(1, 'rgba(132,158,172,0)');
        ctx.fillStyle = sheen;
        ctx.fillRect(-102, -102, 204, 204);
        ctx.restore();
      }
    }
  });
  map.anisotropy = anisotropy;
  return map;
}

function paintHazardStripes(ctx: CanvasRenderingContext2D, width: number, height: number): void {
  ctx.fillStyle = '#292621';
  ctx.fillRect(0, 0, width, height);
  ctx.strokeStyle = '#d9a62d';
  ctx.lineWidth = height * 0.72;
  for (let x = -height; x < width + height; x += height * 1.8) {
    ctx.beginPath();
    ctx.moveTo(x, height + 1);
    ctx.lineTo(x + height, -1);
    ctx.stroke();
  }
}

function makeWallTexture(anisotropy: number): THREE.Texture {
  const map = texture(1024, 160, [113, 121, 125], ctx => {
    ctx.fillStyle = '#404950';
    ctx.fillRect(0, 0, 1024, 160);
    const random = seededRandom(17);
    for (let x = 0; x < 1024; x += 128) {
      const plate = ctx.createLinearGradient(0, 13, 0, 126);
      plate.addColorStop(0, '#a3abb0');
      plate.addColorStop(0.75, x % 256 ? '#838b8e' : '#929a9e');
      plate.addColorStop(1, '#657078');
      ctx.fillStyle = plate;
      ctx.fillRect(x + 1, 13, 126, 112);
      ctx.fillStyle = '#c8d1d6';
      ctx.fillRect(x + 2, 13, 124, 1);
      ctx.fillStyle = '#232b31';
      ctx.fillRect(x + 10, 132, 52, 17);
      for (let y = 135; y < 147; y += 3) {
        ctx.fillStyle = '#566068';
        ctx.fillRect(x + 13, y, 46, 1);
      }
      for (const bx of [x + 6, x + 121]) {
        for (const by of [19, 118]) {
          ctx.fillStyle = '#424a50';
          ctx.fillRect(bx, by, 4, 4);
          ctx.fillStyle = '#c3c8ca';
          ctx.fillRect(bx + 1, by + 1, 2, 1);
        }
      }
    }
    for (let i = 0; i < 3800; i++) {
      ctx.fillStyle = i % 2 ? 'rgba(231,233,226,0.10)' : 'rgba(14,19,26,0.13)';
      ctx.fillRect(random() * 1024, random() * 160, 3, 1);
    }
  });
  map.anisotropy = anisotropy;
  return map;
}

export function createMazeVisuals(
  root: THREE.Group,
  disposables: Disposable[],
  anisotropy: number,
  castShadows: boolean
) {
  function track<T extends Disposable>(value: T): T {
    disposables.push(value);
    return value;
  }

  const steel = track(new THREE.MeshStandardMaterial({ color: 0x444e57, metalness: 0.52, roughness: 0.52 }));
  const dark = track(new THREE.MeshStandardMaterial({ color: 0x26313a, metalness: 0.24, roughness: 0.66 }));
  const yellow = track(new THREE.MeshStandardMaterial({ color: 0xd49a20, metalness: 0.22, roughness: 0.52 }));
  const wood = track(new THREE.MeshStandardMaterial({ color: 0x70513a, roughness: 0.88 }));
  const paint = track(new THREE.MeshBasicMaterial({ color: 0xb99039 }));
  const whiteLight = track(new THREE.MeshBasicMaterial({ color: 0xc9f2ff, toneMapped: false }));
  const redLight = track(new THREE.MeshBasicMaterial({ color: 0xff443a, toneMapped: false }));
  const redCore = track(new THREE.MeshBasicMaterial({ color: 0xff956f, toneMapped: false }));
  const amberLight = track(new THREE.MeshBasicMaterial({ color: 0xffae58, toneMapped: false }));
  const greenLight = track(new THREE.MeshBasicMaterial({ color: 0x73f2aa, toneMapped: false }));
  const wallPanels = track(new THREE.MeshStandardMaterial({
    map: track(makeWallTexture(anisotropy)), metalness: 0.19, roughness: 0.75,
  }));
  const cautionMap = track(texture(256, 116, [205, 158, 45], ctx => {
    ctx.fillStyle = '#e1b340';
    ctx.fillRect(0, 0, 256, 116);
    ctx.fillStyle = '#23201a';
    ctx.fillRect(5, 5, 246, 106);
    ctx.fillStyle = '#e1b340';
    ctx.fillRect(8, 48, 240, 60);
    ctx.textAlign = 'center';
    ctx.font = 'bold 30px sans-serif';
    ctx.fillText('CAUTION', 128, 36);
    ctx.fillStyle = '#23201a';
    ctx.font = 'bold 23px sans-serif';
    ctx.fillText('ROBOT TRAFFIC', 128, 84);
  }));
  const caution = track(new THREE.MeshStandardMaterial({ map: cautionMap, roughness: 0.82 }));
  const hazardMap = track(texture(256, 24, [178, 135, 46], ctx => paintHazardStripes(ctx, 256, 24)));
  hazardMap.wrapS = THREE.RepeatWrapping;
  const barrelRim = track(new THREE.MeshStandardMaterial({
    color: 0x416985, metalness: 0.42, roughness: 0.41,
    polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2,
  }));
  const barrelStripe = track(new THREE.MeshStandardMaterial({
    map: hazardMap, roughness: 0.71, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2,
  }));
  const tapeMap = track(hazardMap.clone());
  tapeMap.repeat.x = 10;
  const tape = track(new THREE.MeshStandardMaterial({ map: tapeMap, roughness: 0.84 }));
  const screen = track(new THREE.MeshBasicMaterial({
    map: track(texture(256, 140, [28, 81, 99], ctx => {
      ctx.fillStyle = '#101c27';
      ctx.fillRect(0, 0, 256, 140);
      ctx.strokeStyle = '#27414f';
      for (let x = 10; x <= 248; x += 15) ctx.strokeRect(x, 20, 0, 105);
      for (let y = 20; y <= 125; y += 15) ctx.strokeRect(10, y, 238, 0);
      const random = seededRandom(66);
      ctx.beginPath();
      for (let x = 12; x < 250; x += 12) {
        ctx.lineTo(x, 69 + 18 * Math.sin(x * 0.061) + 20 * (random() - 0.5));
      }
      ctx.strokeStyle = '#5db7c8';
      ctx.lineWidth = 2;
      ctx.stroke();
      ctx.fillStyle = '#598ca3';
      for (let x = 12; x < 170; x += 8) ctx.fillRect(x, 123 - (4 + random() * 15), 3, 18);
    })),
  }));

  const wireSize = 32;
  const wirePixels = new Uint8Array(wireSize * wireSize * 4);
  for (let y = 0; y < wireSize; y++) {
    for (let x = 0; x < wireSize; x++) {
      const idx = (y * wireSize + x) * 4;
      const tone = x === 1 || y === 1 ? 151 : 78;
      wirePixels.set([tone, tone + 7, tone + 11, x < 4 || y < 4 ? 255 : 0], idx);
    }
  }
  const wireMap = track(new THREE.DataTexture(wirePixels, wireSize, wireSize));
  wireMap.colorSpace = THREE.SRGBColorSpace;
  wireMap.wrapS = wireMap.wrapT = THREE.RepeatWrapping;
  wireMap.repeat.set(35, 16);
  wireMap.minFilter = THREE.LinearMipmapLinearFilter;
  wireMap.magFilter = THREE.LinearFilter;
  wireMap.generateMipmaps = true;
  wireMap.anisotropy = anisotropy;
  wireMap.needsUpdate = true;
  const wire = track(new THREE.MeshStandardMaterial({
    map: wireMap, alphaTest: 0.22, side: THREE.DoubleSide, metalness: 0.35, roughness: 0.56,
  }));

  const glowPixels = new Uint8Array(64 * 4);
  for (let i = 0; i < 64; i++) {
    const distance = Math.abs(i - 31.5) / 31.5;
    glowPixels.set([255, 49, 32, Math.round(135 * (1 - distance) ** 3)], i * 4);
  }
  const glowMap = track(new THREE.DataTexture(glowPixels, 1, 64));
  glowMap.colorSpace = THREE.SRGBColorSpace;
  glowMap.minFilter = glowMap.magFilter = THREE.LinearFilter;
  glowMap.needsUpdate = true;
  const glow = track(new THREE.MeshBasicMaterial({
    map: glowMap, transparent: true, depthWrite: false, toneMapped: false,
    blending: THREE.AdditiveBlending,
  }));
  const shade = track(new THREE.MeshBasicMaterial({
    map: track(texture(128, 128, [0, 0, 0], ctx => {
      const shadow = ctx.createRadialGradient(64, 64, 14, 64, 64, 64);
      shadow.addColorStop(0, 'rgba(2,7,11,0.72)');
      shadow.addColorStop(0.45, 'rgba(2,7,11,0.42)');
      shadow.addColorStop(1, 'rgba(2,7,11,0)');
      ctx.fillStyle = shadow;
      ctx.fillRect(0, 0, 128, 128);
    })),
    transparent: true, depthWrite: false,
  }));

  // Shared geometry keeps trim and hardware cheap and simplifies disposal.
  const cube = track(new THREE.BoxGeometry(1, 1, 1));
  const plane = track(new THREE.PlaneGeometry(1, 1));
  const cylinder = track(new THREE.CylinderGeometry(1, 1, 1, 24));

  function box(
    parent: THREE.Object3D, material: THREE.Material,
    x: number, y: number, z: number, w: number, h: number, d: number
  ): THREE.Mesh {
    const mesh = new THREE.Mesh(cube, material);
    mesh.position.set(x, y, z);
    mesh.scale.set(w, h, d);
    parent.add(mesh);
    return mesh;
  }

  function plate(
    parent: THREE.Object3D, material: THREE.Material,
    x: number, y: number, z: number, w: number, h: number
  ): THREE.Mesh {
    const mesh = new THREE.Mesh(plane, material);
    mesh.position.set(x, y, z);
    mesh.scale.set(w, h, 1);
    parent.add(mesh);
    return mesh;
  }

  function addWall(
    x: number, z: number, length: number, height: number, thickness: number,
    rotation: number, featured: boolean
  ): void {
    const wall = new THREE.Group();
    wall.position.set(x, 0, z);
    wall.rotation.y = rotation;
    root.add(wall);

    const front = thickness / 2;
    const facing = plate(wall, wallPanels, 0, height / 2, front + 0.001, length, height - 0.03);
    facing.receiveShadow = true;
    box(wall, steel, 0, height - 0.014, 0, length, 0.028, thickness + 0.014);
    box(wall, dark, 0, height - 0.052, front, length, 0.055, 0.012);
    box(wall, dark, 0, 0.024, front, length, 0.048, 0.009);
    for (const y of [0.125, 0.16]) {
      box(wall, steel, 0, y, -front - 0.023, length, 0.018, 0.034);
    }

    // The wall's inner face is local +Z. Floor tape sits outside the red line.
    const stripe = plate(wall, tape, 0, 0.0018, front + 0.07, length - 0.16, 0.026);
    stripe.rotation.x = -Math.PI / 2;

    for (const fraction of [-0.33, 0, 0.33]) {
      const px = fraction * length;
      box(wall, dark, px, height - 0.105, front + 0.007, 0.4, 0.044, 0.024);
      box(wall, whiteLight, px, height - 0.105, front + 0.021, 0.34, 0.018, 0.006);
    }

    for (const [i, fraction] of [-0.48, -0.165, 0.165, 0.48].entries()) {
      const px = fraction * length;
      box(wall, steel, px, height / 2, front + 0.007, 0.06, height - 0.018, 0.025);
      box(wall, yellow, px, (height - 0.14) / 2, front + 0.022, 0.018, height - 0.14, 0.008);
      box(wall, steel, px, height - 0.02, front - 0.014, 0.072, 0.037, 0.095);
      box(wall, i % 2 ? greenLight : amberLight, px, height - 0.059, front + 0.022, 0.024, 0.017, 0.01);
      box(wall, steel, px, 0.09, -front - 0.04, 0.085, 0.18, 0.09);
    }

    plate(wall, caution, -length * 0.23, 0.255, front + 0.004, 0.24, 0.108);
    if (featured) {
      box(wall, dark, length * 0.22, 0.29, front + 0.013, 0.32, 0.182, 0.029);
      plate(wall, screen, length * 0.22, 0.29, front + 0.029, 0.289, 0.151);
    }
    box(wall, steel, length * 0.37, 0.28, front + 0.016, 0.092, 0.128, 0.033);
    box(wall, amberLight, length * 0.37, 0.312, front + 0.034, 0.014, 0.014, 0.005);
  }

  function addServiceApron(roomSize: number, thickness: number): void {
    const edge = roomSize / 2 + thickness;
    const lane = edge + 0.21;
    const length = roomSize + 2 * thickness;
    for (const side of [-1, 1]) {
      box(root, dark, side * lane, -0.001, 0, 0.3, 0.012, length + 0.3);
      box(root, paint, side * (lane + 0.17), 0.007, 0, 0.013, 0.001, length + 0.33);
      for (const offset of [-0.068, 0.062]) {
        box(root, steel, side * lane + offset, 0.028, 0, 0.025, 0.044, length);
      }
      for (const fraction of [-0.38, -0.10, 0.20, 0.43]) {
        const z = fraction * length;
        box(root, steel, side * lane, 0.018, z, 0.23, 0.032, 0.043);
        box(root, yellow, side * (lane + 0.135), 0.098, z, 0.057, 0.19, 0.055);
      }
    }
    box(root, dark, 0, 0.001, lane, length + 0.66, 0.016, 0.32);
    box(root, paint, 0, 0.011, lane + 0.17, length + 0.68, 0.001, 0.014);
    for (const x of [-1.59, -0.59, 0.83, 1.52]) {
      box(root, dark, x, 0.134, lane, 0.17, 0.268, 0.19);
      box(root, steel, x, 0.272, lane, 0.18, 0.024, 0.20);
      box(root, amberLight, x, 0.273, lane - 0.076, 0.028, 0.026, 0.019);
    }
  }

  function addFence(x: number, z: number, width: number, height: number, depth: number): void {
    const fence = new THREE.Group();
    fence.position.set(x, 0, z);
    root.add(fence);
    addContactShade(fence, 0.001, width * 1.2, 0.29);
    const post = 0.034;
    const rail = 0.028;
    const lampHeight = 0.018;
    const top = height - lampHeight;
    const outer = (width - post) / 2;
    const panel = plate(fence, wire, 0, top / 2 + 0.012, 0, width - post * 2, top - 0.07);
    panel.receiveShadow = true;
    for (const px of [-outer, 0, outer]) {
      box(fence, yellow, px, top / 2, 0, post, top, depth - 0.013).castShadow = castShadows;
      box(fence, steel, px, 0.009, 0, post * 1.45, 0.018, depth);
      box(fence, amberLight, px, top + lampHeight / 2, 0, 0.018, lampHeight, 0.024);
    }
    for (const y of [0.055, 0.109, top - rail / 2]) {
      box(fence, yellow, 0, y, 0, width, rail, depth - 0.01).castShadow = castShadows;
    }
    for (const side of [-1, 1]) {
      const sign = plate(fence, caution, side * width * 0.25, height * 0.68, side * 0.009, width * 0.23, 0.09);
      if (side < 0) sign.rotation.y = Math.PI;
    }
  }

  function addRedStrip(x: number, z: number, w: number, d: number, name: string): void {
    const horizontal = w > d;
    const strip = plate(root, redLight, x, 0.0025, z, w, d);
    strip.rotation.x = -Math.PI / 2;
    strip.name = name;
    const width = Math.min(w, d);
    const core = plate(root, redCore, x, 0.0028, z, horizontal ? w : width * 0.35, horizontal ? width * 0.35 : d);
    core.rotation.x = -Math.PI / 2;
    const halo = plate(root, glow, x, 0.0014, z, Math.max(w, d) + 0.11, width + 0.115);
    halo.rotation.x = -Math.PI / 2;
    if (!horizontal) halo.rotateZ(Math.PI / 2);
    // Draw the feathered light on the floor, beneath the solid stripe and route.
    halo.renderOrder = 2;
  }

  function addContactShade(parent: THREE.Object3D, y: number, w: number, d: number): void {
    const decal = plate(parent, shade, 0.012, y, -0.012, w, d);
    decal.rotation.x = -Math.PI / 2;
  }

  function addFloorCorners(parent: THREE.Object3D, y: number, halfW: number, halfD: number): void {
    const length = 0.033;
    const width = 0.008;
    for (const sx of [-1, 1]) {
      for (const sz of [-1, 1]) {
        box(parent, paint, sx * (halfW - length / 2), y, sz * (halfD - width / 2), length, 0.001, width);
        box(parent, paint, sx * (halfW - width / 2), y, sz * (halfD - length / 2), width, 0.001, length);
      }
    }
  }

  function addBarrelDetails(mesh: THREE.Mesh, radius: number, height: number): void {
    for (const [y, material] of [
      [-0.34, barrelStripe], [-0.20, barrelRim], [0.12, barrelRim], [0.36, barrelStripe],
    ] as const) {
      const band = new THREE.Mesh(cylinder, material);
      band.position.y = height * y;
      band.scale.set(radius, y === -0.34 || y === 0.36 ? 0.024 : 0.009, radius);
      mesh.add(band);
    }
    box(mesh, steel, radius * 0.35, height / 2 - 0.001, 0, 0.028, 0.002, 0.028);
  }

  function addCrateDetails(
    mesh: THREE.Mesh, material: THREE.Material, width: number, depth: number, height: number
  ): void {
    const palletHeight = 0.032;
    const cartonHeight = (height - palletHeight) / 2;
    box(mesh, wood, 0, -height / 2 + palletHeight - 0.006, 0, width, 0.012, depth);
    for (const z of [-0.31, 0, 0.31]) {
      box(mesh, wood, 0, -height / 2 + 0.01, depth * z, width, 0.02, depth * 0.23);
    }
    for (const level of [0, 1]) {
      for (const side of [-1, 1]) {
        box(mesh, material, side * width * 0.246,
          -height / 2 + palletHeight + cartonHeight * (level + 0.5), 0,
          width * 0.48, cartonHeight - 0.002, depth * 0.965).castShadow = castShadows;
      }
    }
  }

  return {
    yellow, addWall, addServiceApron, addFence, addRedStrip, addContactShade, addFloorCorners,
    addBarrelDetails, addCrateDetails,
  };
}
