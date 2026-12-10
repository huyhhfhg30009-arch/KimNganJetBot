import * as THREE from 'three';

/**
 * Official AprilRobotics tag36h11 10x10 bit matrices (outer white quiet ring + 8x8 black/data grid)
 * verified directly against https://github.com/AprilRobotics/apriltag-imgs (tag36_11_00000..00003.png).
 * '1' = white pixel, '0' = black pixel.
 */
export const TAG36H11_MATRICES: Record<number, readonly string[]> = {
  0: [
    '1111111111',
    '1000000001',
    '1011010101',
    '1001110101',
    '1001100001',
    '1010100001',
    '1001011001',
    '1000010001',
    '1000000001',
    '1111111111',
  ],
  1: [
    '1111111111',
    '1000000001',
    '1011011001',
    '1001011101',
    '1011110001',
    '1001100001',
    '1010110101',
    '1000100101',
    '1000000001',
    '1111111111',
  ],
  2: [
    '1111111111',
    '1000000001',
    '1011011101',
    '1001001001',
    '1010000001',
    '1000100101',
    '1000010001',
    '1000111001',
    '1000000001',
    '1111111111',
  ],
  3: [
    '1111111111',
    '1000000001',
    '1011100101',
    '1000011101',
    '1010011101',
    '1010100101',
    '1011001001',
    '1001100001',
    '1000000001',
    '1111111111',
  ],
};

/**
 * Generates a crisp, pixel-accurate tag36h11 CanvasTexture for ID 0..3 with
 * white quiet zone and physical tag size fidelity. Automatically upgrades
 * from /assets/apriltag/tag36_11_0000{id}.png if present while rendering
 * instantaneously from the exact official bit matrix with zero flicker.
 */
export function createAprilTagTexture(
  tagId: number,
  maxAnisotropy = 4
): THREE.Texture {
  const safeId = tagId in TAG36H11_MATRICES ? tagId : 0;
  const matrix = TAG36H11_MATRICES[safeId];

  if (typeof document === 'undefined') {
    const tex = new THREE.DataTexture(new Uint8Array([255, 255, 255, 255]), 1, 1);
    tex.needsUpdate = true;
    return tex;
  }

  const canvas = document.createElement('canvas');
  canvas.width = 512;
  canvas.height = 512;
  const ctx = canvas.getContext('2d')!;

  const drawFallbackMatrix = () => {
    ctx.imageSmoothingEnabled = false;
    ctx.fillStyle = '#ffffff';
    ctx.fillRect(0, 0, 512, 512);

    // Draw the 10x10 matrix centered inside a subtle outer white margin (quiet zone)
    const pad = 26;
    const gridPx = 512 - pad * 2;
    const cellPx = gridPx / 10;

    for (let r = 0; r < 10; r++) {
      const row = matrix[r];
      for (let c = 0; c < 10; c++) {
        ctx.fillStyle = row[c] === '1' ? '#ffffff' : '#0b0d10';
        ctx.fillRect(
          Math.round(pad + c * cellPx),
          Math.round(pad + r * cellPx),
          Math.ceil(cellPx),
          Math.ceil(cellPx)
        );
      }
    }
  };

  drawFallbackMatrix();

  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.magFilter = THREE.NearestFilter;
  texture.minFilter = THREE.LinearMipmapLinearFilter;
  texture.anisotropy = maxAnisotropy;
  texture.needsUpdate = true;

  // Attempt to load the official PNG downloaded from AprilRobotics/apriltag-imgs
  if (typeof Image !== 'undefined') {
    const img = new Image();
    const padded = String(safeId).padStart(5, '0');
    img.onload = () => {
      ctx.imageSmoothingEnabled = false;
      ctx.fillStyle = '#ffffff';
      ctx.fillRect(0, 0, 512, 512);
      const pad = 26;
      const gridPx = 512 - pad * 2;
      ctx.drawImage(img, pad, pad, gridPx, gridPx);
      texture.needsUpdate = true;
    };
    img.src = `/assets/apriltag/tag36_11_${padded}.png`;
  }

  return texture;
}

/**
 * Creates a small clean nameplate texture ("TAG 0", "TAG 1", ...) mounted below
 * the AprilTag square on the white signboard frame for human readability.
 */
export function createTagLabelTexture(
  tagId: number,
  subtitle: string
): THREE.Texture {
  if (typeof document === 'undefined') {
    const tex = new THREE.DataTexture(new Uint8Array([255, 255, 255, 255]), 1, 1);
    tex.needsUpdate = true;
    return tex;
  }

  const canvas = document.createElement('canvas');
  canvas.width = 256;
  canvas.height = 64;
  const ctx = canvas.getContext('2d')!;

  ctx.fillStyle = '#f8fafc';
  ctx.fillRect(0, 0, 256, 64);

  ctx.fillStyle = '#0f172a';
  ctx.font = 'bold 26px Inter, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(`TAG ${tagId} · ${subtitle}`, 128, 34);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.needsUpdate = true;
  return tex;
}
