import { addBoardDetails, fanBladeGeometry, fanHousingGeometry, hardware, lidarSupportGeometry } from './jetbotHardware';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import { JETBOT } from './jetbotDimensions';
import * as THREE from 'three';
import type { TelemetryData } from './kinematics';

export interface JetBotModelHandles {
  root: THREE.Group;
  groups: {
    chassis: THREE.Group;
    motors: THREE.Group;
    leftWheel: THREE.Group;
    rightWheel: THREE.Group;
    frontCaster: THREE.Group;
    rearCaster: THREE.Group;
    smaConnectors: THREE.Group;
    battery: THREE.Group;
    wavesharePcb: THREE.Group;
    antennas: THREE.Group;
    jetsonNano: THREE.Group;
    cameraAssy: THREE.Group;
    rplidarAssy: THREE.Group;
  };
  animatable: {
    leftWheelSpin: THREE.Group;
    rightWheelSpin: THREE.Group;
    frontCasterSwivel: THREE.Group;
    frontCasterRoller: THREE.Mesh;
    rearCasterSwivel: THREE.Group;
    rearCasterRoller: THREE.Mesh;
    fanImpeller: THREE.Group;
    rplidarTurret: THREE.Group;
    rplidarPulley: THREE.Group;
    powerSwitchKnob: THREE.Mesh;
    ledIndicators: THREE.Mesh[];
  };
  fpvCameraAnchor: THREE.Object3D;
  lidarOriginAnchor: THREE.Object3D;
  updateOledScreen: (telemetry: TelemetryData) => void;
}

/**
 * Generates a metallic micro-flake bump texture for the powder-coated green chassis.
 */
function createPowderCoatBumpTexture(): THREE.CanvasTexture {
  const canvas = document.createElement('canvas');
  canvas.width = 256;
  canvas.height = 256;
  const ctx = canvas.getContext('2d')!;
  ctx.fillStyle = '#808080';
  ctx.fillRect(0, 0, 256, 256);
  for (let i = 0; i < 4500; i++) {
    const v = 100 + Math.floor(Math.random() * 56);
    ctx.fillStyle = `rgb(${v},${v},${v})`;
    ctx.fillRect(
      Math.floor(Math.random() * 256),
      Math.floor(Math.random() * 256),
      2,
      2
    );
  }
  const tex = new THREE.CanvasTexture(canvas);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(6, 6);
  return tex;
}

/**
 * Generates the AWM 20706 105C 60V VW-1 white & blue CSI ribbon cable texture.
 */
function createRibbonCableTexture(maxAnisotropy = 4): THREE.CanvasTexture {
  const canvas = document.createElement('canvas');
  canvas.width = 512;
  canvas.height = 1024;
  const ctx = canvas.getContext('2d')!;

  // White FFC base
  ctx.fillStyle = '#f1f5f9';
  ctx.fillRect(0, 0, 512, 1024);

  // Subtle vertical conductor traces
  ctx.fillStyle = '#e2e8f0';
  for (let i = 1; i < 16; i++) {
    const x = i * 32;
    ctx.fillRect(x - 6, 0, 12, 1024);
  }

  // Blue reinforcement tape at both ends
  ctx.fillStyle = '#0284c7';
  ctx.fillRect(0, 0, 512, 95);
  ctx.fillRect(0, 929, 512, 95);

  // Technical print lines: AWM 20706 105C 60V VW-1
  ctx.save();
  ctx.translate(256, 512);
  ctx.rotate(-Math.PI / 2);
  ctx.fillStyle = '#1e293b';
  ctx.font = 'bold 24px monospace';
  const specStr = 'AWM 20706 105C 60V VW-1   AWM 20706 105C 60V VW-1';
  const cols = [-165, -75, 15, 105, 195];
  for (const yOffset of cols) {
    ctx.fillText(specStr, -420, yOffset);
  }
  ctx.restore();

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = maxAnisotropy;
  return tex;
}

/**
 * Generates the RPLIDAR top cap engraved medallion texture.
 */
function createRplidarTopTexture(maxAnisotropy = 4): THREE.CanvasTexture {
  const canvas = document.createElement('canvas');
  canvas.width = 512;
  canvas.height = 512;
  const ctx = canvas.getContext('2d')!;

  ctx.fillStyle = '#181a1f';
  ctx.fillRect(0, 0, 512, 512);

  // Recessed inner ring
  ctx.strokeStyle = '#0c0d10';
  ctx.lineWidth = 6;
  ctx.beginPath();
  ctx.arc(256, 256, 130, 0, Math.PI * 2);
  ctx.stroke();

  ctx.fillStyle = '#14161a';
  ctx.beginPath();
  ctx.arc(256, 256, 126, 0, Math.PI * 2);
  ctx.fill();

  // Engraved RPLIDAR text
  ctx.fillStyle = '#525866';
  ctx.font = 'bold 42px sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText('RPLIDAR', 256, 256);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = maxAnisotropy;
  return tex;
}

/**
 * Generates the Waveshare U-Bridge logo texture.
 */
function createWaveshareBridgeTexture(): THREE.CanvasTexture {
  const canvas = document.createElement('canvas');
  canvas.width = 256;
  canvas.height = 256;
  const ctx = canvas.getContext('2d')!;
  ctx.fillStyle = '#141619';
  ctx.fillRect(0, 0, 256, 256);

  ctx.strokeStyle = '#334155';
  ctx.lineWidth = 4;
  ctx.strokeRect(8, 8, 240, 240);

  ctx.fillStyle = '#f8fafc';
  ctx.font = 'bold 54px sans-serif';
  ctx.textAlign = 'center';
  ctx.fillText('W', 115, 130);
  ctx.font = 'bold 24px sans-serif';
  ctx.fillText('Waveshare', 128, 178);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

/**
 * Builds the complete, high-precision procedural 3D model of the NVIDIA JetBot (Waveshare ROS AI Kit).
 * Scale convention: 1 scene unit = 100 mm (so 213.25mm diameter = 2.1325 units).
 * Ground contact is at Y = 0.
 */
export function buildJetBotModel(maxAnisotropy = 4): JetBotModelHandles {
  const root = new THREE.Group();
  root.name = 'NVIDIA_JetBot_ROS_AI_Kit';

  // Sub-groups for exploded view and step-by-step assembly
  const chassis = new THREE.Group();
  chassis.name = 'Chassis_Underbody';
  const motors = new THREE.Group();
  motors.name = 'DC_Encoder_Motors';
  const leftWheel = new THREE.Group();
  leftWheel.name = 'Left_Drive_Wheel';
  const rightWheel = new THREE.Group();
  rightWheel.name = 'Right_Drive_Wheel';
  const frontCaster = new THREE.Group();
  frontCaster.name = 'Front_Swivel_Caster';
  const rearCaster = new THREE.Group();
  rearCaster.name = 'Rear_Swivel_Caster';
  const smaConnectors = new THREE.Group();
  smaConnectors.name = 'SMA_Bulkheads';
  const battery = new THREE.Group();
  battery.name = 'Battery_18650_3S';
  const wavesharePcb = new THREE.Group();
  wavesharePcb.name = 'Waveshare_Expansion_PCB';
  const antennas = new THREE.Group();
  antennas.name = 'Dual_WiFi_Antennas';
  const jetsonNano = new THREE.Group();
  jetsonNano.name = 'NVIDIA_Jetson_Nano';
  const cameraAssy = new THREE.Group();
  cameraAssy.name = 'Front_CSI_Camera_Assy';
  const rplidarAssy = new THREE.Group();
  rplidarAssy.name = 'Top_RPLIDAR_A1_Assy';

  root.add(
    chassis,
    motors,
    leftWheel,
    rightWheel,
    frontCaster,
    rearCaster,
    smaConnectors,
    battery,
    wavesharePcb,
    antennas,
    jetsonNano,
    cameraAssy,
    rplidarAssy
  );

  // Shared PBR Materials
  const powderBump = createPowderCoatBumpTexture();
  const greenChassisMat = new THREE.MeshStandardMaterial({
    color: 0x317d46, // Metallic green anodized / powder-coated
    roughness: 0.4,
    metalness: 0.6,
    bumpMap: powderBump,
    bumpScale: 0.004,
  });

  const blueRimMat = new THREE.MeshPhysicalMaterial({
    color: 0x0066cc, // Metallic blue rim
    metalness: 0.9,
    roughness: 0.15,
    clearcoat: 0.85,
    clearcoatRoughness: 0.12,
  });

  const tireRubberMat = new THREE.MeshStandardMaterial({
    color: 0x16181c,
    roughness: 0.85,
    metalness: 0.05,
  });

  const casterRubberMat = new THREE.MeshStandardMaterial({
    color: 0x454952,
    roughness: 0.8,
    metalness: 0.08,
  });

  const silverMetalMat = new THREE.MeshStandardMaterial({
    color: 0xd4d8de,
    metalness: 0.88,
    roughness: 0.22,
  });

  const chromeMat = new THREE.MeshPhysicalMaterial({
    color: 0xf1f5f9,
    metalness: 0.95,
    roughness: 0.1,
    clearcoat: 0.5,
  });

  const brassMat = new THREE.MeshStandardMaterial({
    color: 0xd4af37,
    metalness: 0.86,
    roughness: 0.24,
  });

  const goldMat = new THREE.MeshStandardMaterial({
    color: 0xfbbf24,
    metalness: 0.92,
    roughness: 0.16,
  });

  const blackPcbMat = new THREE.MeshStandardMaterial({
    color: 0x15181e,
    roughness: 0.42,
    metalness: 0.25,
  });

  const matteBlackPlasticMat = new THREE.MeshStandardMaterial({
    color: 0x1a1d24,
    roughness: 0.68,
    metalness: 0.12,
  });

  const anodizedBlackHeatsinkMat = new THREE.MeshStandardMaterial({
    color: 0x181b20,
    roughness: 0.36,
    metalness: 0.72,
  });

  const blue18650Mat = new THREE.MeshStandardMaterial({
    color: 0x1d70b8,
    roughness: 0.32,
    metalness: 0.18,
  });

  const usbBlueMat = new THREE.MeshStandardMaterial({
    color: 0x0284c7,
    roughness: 0.3,
    metalness: 0.1,
  });

  const whiteConnectorMat = new THREE.MeshStandardMaterial({
    color: 0xf1f5f9,
    roughness: 0.5,
    metalness: 0.05,
  });

  // ============================================================================
  // 1. UNDERBODY & DRIVETRAIN (Y_chassis = 0.42)
  // ============================================================================
  const CHASSIS_Y = 0.42;
  const CHASSIS_RADIUS = JETBOT.width / 2 - 0.004;

  // Build circular plate with 2 side wheel cutouts and 2 central wire slots
  const chassisShape = new THREE.Shape();
  const segments = 96;
  const cutoutHalfZ = 0.37;
  const cutoutInnerX = 0.62;

  // Trace perimeter counter-clockwise with rectangular wheel bays on +X and -X
  const pts: THREE.Vector2[] = [];
  const startAngle = Math.asin(cutoutHalfZ / CHASSIS_RADIUS);
  // Top-right arc from +cutoutHalfZ to PI - startAngle (front nose)
  for (let i = 0; i <= 32; i++) {
    const a = startAngle + (i / 32) * (Math.PI - 2 * startAngle);
    pts.push(new THREE.Vector2(Math.cos(a) * CHASSIS_RADIUS, Math.sin(a) * CHASSIS_RADIUS));
  }
  // Left wheel cutout (-X)
  pts.push(new THREE.Vector2(-cutoutInnerX, cutoutHalfZ));
  pts.push(new THREE.Vector2(-cutoutInnerX, -cutoutHalfZ));
  // Bottom arc (rear tail)
  for (let i = 0; i <= 32; i++) {
    const a = Math.PI + startAngle + (i / 32) * (Math.PI - 2 * startAngle);
    pts.push(new THREE.Vector2(Math.cos(a) * CHASSIS_RADIUS, Math.sin(a) * CHASSIS_RADIUS));
  }
  // Right wheel cutout (+X)
  pts.push(new THREE.Vector2(cutoutInnerX, -cutoutHalfZ));
  pts.push(new THREE.Vector2(cutoutInnerX, cutoutHalfZ));

  chassisShape.setFromPoints(pts);
  chassisShape.closePath();

  // Add 2 central rectangular holes for encoder cable routing
  for (const zHole of [-0.22, 0.22]) {
    const hole = new THREE.Path();
    const hw = 0.085;
    const hd = 0.042;
    hole.moveTo(-hw, zHole - hd);
    hole.lineTo(hw, zHole - hd);
    hole.lineTo(hw, zHole + hd);
    hole.lineTo(-hw, zHole + hd);
    hole.closePath();
    chassisShape.holes.push(hole);
  }

  const chassisGeo = new THREE.ExtrudeGeometry(chassisShape, {
    depth: 0.032,
    bevelEnabled: true,
    bevelThickness: 0.004,
    bevelSize: 0.004,
    bevelSegments: 2,
  });
  chassisGeo.rotateX(Math.PI / 2);
  const chassisMesh = new THREE.Mesh(chassisGeo, greenChassisMat);
  chassisMesh.position.y = CHASSIS_Y + 0.016;
  chassisMesh.castShadow = true;
  chassisMesh.receiveShadow = true;
  chassis.add(chassisMesh);

  // Top screw heads on green chassis plate
  const screwHeadGeo = new THREE.CylinderGeometry(0.022, 0.022, 0.012, 12);
  const chassisScrews: Array<[number, number]> = [
    [-0.24, 0.72],
    [0.24, 0.72],
    [-0.24, -0.72],
    [0.24, -0.72],
    [-0.14, 0.88],
    [0.14, 0.88],
  ];
  const fasteners = hardware(chassis);
  for (const [sx, sz] of chassisScrews) {
    fasteners.screw(sx, CHASSIS_Y + 0.024, sz, chromeMat, matteBlackPlasticMat);
  }
  fasteners.finish();

  // 2 DC Gearmotors & Green L-Brackets + Encoder PCBs + Wire Harnesses
  const WHEEL_Y = 0.33;
  for (const side of [-1, 1] as const) {
    const mGroup = new THREE.Group();

    // Green L-Bracket
    const vPlate = new THREE.Mesh(
      new THREE.BoxGeometry(0.028, 0.22, 0.24),
      greenChassisMat
    );
    vPlate.position.set(side * 0.59, WHEEL_Y + 0.02, 0);
    mGroup.add(vPlate);

    const hPlate = new THREE.Mesh(
      new THREE.BoxGeometry(0.14, 0.024, 0.24),
      greenChassisMat
    );
    hPlate.position.set(side * 0.52, CHASSIS_Y - 0.012, 0);
    mGroup.add(hPlate);

    // Silver Cylindrical DC Motor + Gearbox
    const gearbox = new THREE.Mesh(
      new THREE.CylinderGeometry(0.11, 0.11, 0.22, 24),
      silverMetalMat
    );
    gearbox.rotation.z = Math.PI / 2;
    gearbox.position.set(side * 0.46, WHEEL_Y, 0);
    gearbox.castShadow = true;
    mGroup.add(gearbox);

    const motorBody = new THREE.Mesh(
      new THREE.CylinderGeometry(0.102, 0.102, 0.23, 24),
      silverMetalMat
    );
    motorBody.rotation.z = Math.PI / 2;
    motorBody.position.set(side * 0.235, WHEEL_Y, 0);
    motorBody.castShadow = true;
    mGroup.add(motorBody);

    // Black Encoder PCB & magnetic disk at motor tail (inner side)
    const encoderDisk = new THREE.Mesh(
      new THREE.CylinderGeometry(0.104, 0.104, 0.045, 24),
      matteBlackPlasticMat
    );
    encoderDisk.rotation.z = Math.PI / 2;
    encoderDisk.position.set(side * 0.1, WHEEL_Y, 0);
    mGroup.add(encoderDisk);

    // White 6-pin JST connector on encoder
    const jstConn = new THREE.Mesh(
      new THREE.BoxGeometry(0.035, 0.055, 0.095),
      whiteConnectorMat
    );
    jstConn.position.set(
      side * 0.095,
      WHEEL_Y - 0.01,
      side > 0 ? -0.05 : 0.05
    );
    mGroup.add(jstConn);

    // Braided black encoder cable looping through the central slot up to Waveshare PCB
    const slotZ = side > 0 ? -0.22 : 0.22;
    const cableCurve = new THREE.CatmullRomCurve3([
      new THREE.Vector3(side * 0.09, WHEEL_Y - 0.01, side > 0 ? -0.08 : 0.08),
      new THREE.Vector3(side * 0.05, WHEEL_Y + 0.02, slotZ),
      new THREE.Vector3(side * 0.04, CHASSIS_Y + 0.12, slotZ * 0.8),
      new THREE.Vector3(side * 0.35, CHASSIS_Y + 0.24, 0.05),
    ]);
    const cableGeo = new THREE.TubeGeometry(cableCurve, 20, 0.016, 8, false);
    const cableMesh = new THREE.Mesh(cableGeo, matteBlackPlasticMat);
    mGroup.add(cableMesh);

    // Output D-shaft
    const shaft = new THREE.Mesh(
      new THREE.CylinderGeometry(0.03, 0.03, 0.29, 16),
      silverMetalMat
    );
    shaft.rotation.z = Math.PI / 2;
    shaft.position.set(side * 0.705, WHEEL_Y, 0);
    mGroup.add(shaft);

    motors.add(mGroup);
  }

  // Main Drive Wheels (Left = +X, Right = -X in robot local frame where +Z is front)
  function buildDriveWheel(side: 1 | -1): {
    holder: THREE.Group;
    spinGroup: THREE.Group;
  } {
    const holder = new THREE.Group();
    const spinGroup = new THREE.Group();
    const tireWidth = 0.26;
    const wheelCenterX = side * (JETBOT.width - tireWidth) / 2;
    spinGroup.position.set(wheelCenterX, WHEEL_Y, 0);
    holder.add(spinGroup);

    // Brass hexagonal coupling on inner side
    const hexCoupling = new THREE.Mesh(
      new THREE.CylinderGeometry(0.058, 0.058, 0.16, 6),
      brassMat
    );
    hexCoupling.rotation.z = Math.PI / 2;
    hexCoupling.position.x = -side * 0.13;
    spinGroup.add(hexCoupling);

    // Matte black rubber tire barrel with recessed sidewall profile
    const tireOuterRadius = WHEEL_Y - 0.021;
    const tireInnerRadius = 0.255;

    const tireShape = new THREE.Shape();
    tireShape.absarc(0, 0, tireOuterRadius, 0, Math.PI * 2, false);
    const tireHole = new THREE.Path();
    tireHole.absarc(0, 0, tireInnerRadius, 0, Math.PI * 2, true);
    tireShape.holes.push(tireHole);

    const tireGeo = new THREE.ExtrudeGeometry(tireShape, {
      depth: tireWidth - 0.02,
      bevelEnabled: true,
      bevelThickness: 0.01,
      bevelSize: 0.008,
      bevelSegments: 3,
      curveSegments: 36,
    });
    tireGeo.translate(0, 0, -(tireWidth - 0.02) / 2);
    tireGeo.rotateY(Math.PI / 2);
    const tireMesh = new THREE.Mesh(tireGeo, tireRubberMat);
    tireMesh.castShadow = true;
    tireMesh.receiveShadow = true;
    spinGroup.add(tireMesh);

    // Raised 3D off-road tire tread blocks around circumference
    // Wrap alternating stepped rubber ribs around the tire in local axle coordinates.
    const treadBlocks: THREE.BufferGeometry[] = [];
    const numTreads = 34;
    for (let i = 0; i < numTreads; i++) {
      for (let row = -2; row <= 2; row++) {
        const angle = (i + (Math.abs(row) % 2) * 0.5) * Math.PI * 2 / numTreads;
        const block = new THREE.BoxGeometry(0.041, 0.018, 0.031);
        block.translate(row * 0.047, 0.321, 0).rotateX(angle);
        treadBlocks.push(block);
        if (row < 2) {
          const bridge = new THREE.BoxGeometry(0.013, 0.018, 0.043);
          bridge.translate((row + 0.5) * 0.047, 0.321, 0)
            .rotateX((i + 0.25) * Math.PI * 2 / numTreads);
          treadBlocks.push(bridge);
        }
      }
    }
    const tread = new THREE.Mesh(mergeGeometries(treadBlocks), tireRubberMat);
    spinGroup.add(tread);
    for (const block of treadBlocks) block.dispose();

    const rimHardware = hardware(spinGroup);
    for (const radius of [0.266, 0.274, 0.301, 0.31]) {
      rimHardware.add(tireRubberMat, new THREE.TorusGeometry(radius, 0.003, 6, 60)
        .rotateY(Math.PI / 2), side * 0.13, 0, 0);
    }
    rimHardware.add(blueRimMat, new THREE.TorusGeometry(0.067, 0.008, 8, 32)
      .rotateY(Math.PI / 2), side * 0.103, 0, 0);
    rimHardware.add(chromeMat, new THREE.CylinderGeometry(0.038, 0.038, 0.012, 6)
      .rotateZ(Math.PI / 2), side * 0.116, 0, 0);
    rimHardware.box(matteBlackPlasticMat, side * 0.123, 0, 0, 0.002, 0.042, 0.008);
    rimHardware.box(matteBlackPlasticMat, side * 0.123, 0, 0, 0.002, 0.008, 0.042);
    rimHardware.finish();

    const lip = new THREE.Mesh(new THREE.TorusGeometry(tireInnerRadius, 0.009, 8, 48), blueRimMat);
    lip.rotation.y = Math.PI / 2;
    lip.position.x = side * (tireWidth / 2 - 0.01);
    spinGroup.add(lip);

    // Metallic Anodized Blue Rim: outer barrel + center hub + 5 twin-spoke pairs (10 spokes)
    const rimBarrelGeo = new THREE.CylinderGeometry(
      tireInnerRadius + 0.004,
      tireInnerRadius + 0.004,
      tireWidth - 0.01,
      36,
      1,
      true
    );
    rimBarrelGeo.rotateZ(Math.PI / 2);
    const rimBarrel = new THREE.Mesh(rimBarrelGeo, blueRimMat);
    rimBarrel.material.side = THREE.DoubleSide;
    spinGroup.add(rimBarrel);

    // Center hub cylinder
    const hubMesh = new THREE.Mesh(
      new THREE.CylinderGeometry(0.068, 0.068, 0.16, 24).rotateZ(Math.PI / 2),
      blueRimMat
    );
    hubMesh.position.x = side * 0.02;
    spinGroup.add(hubMesh);

    // Ten flared spokes with a shallow dish towards the hub.
    const spokeProfile = new THREE.Shape();
    spokeProfile.moveTo(-0.012, 0.052);
    spokeProfile.lineTo(0.012, 0.052);
    spokeProfile.lineTo(0.031, 0.258);
    spokeProfile.lineTo(-0.031, 0.258);
    spokeProfile.closePath();
    const spokeGeo = new THREE.ExtrudeGeometry(spokeProfile, {
      depth: 0.023, bevelSize: 0.003, bevelThickness: 0.003, bevelSegments: 2,
    }).translate(0, 0, -0.0115).rotateY(Math.PI / 2).rotateZ(-side * 0.12);
    const spokes = Array.from({ length: 10 }, (_, i) =>
      spokeGeo.clone().rotateX(i * Math.PI / 5));
    const spokeMesh = new THREE.Mesh(mergeGeometries(spokes), blueRimMat);
    spokeMesh.position.x = side * 0.077;
    spinGroup.add(spokeMesh);
    for (const geometry of spokes) geometry.dispose();
    spokeGeo.dispose();

    // Silver M4 center hub screw & washer
    const centerScrew = new THREE.Mesh(
      new THREE.CylinderGeometry(0.032, 0.032, 0.03, 16).rotateZ(Math.PI / 2),
      chromeMat
    );
    centerScrew.position.x = side * 0.105;
    spinGroup.add(centerScrew);

    return { holder, spinGroup };
  }

  const leftW = buildDriveWheel(1);
  leftWheel.add(leftW.holder);
  const rightW = buildDriveWheel(-1);
  rightWheel.add(rightW.holder);

  // Swivel Caster Wheels (Front Z = +0.72, Rear Z = -0.72)
  function buildSwivelCaster(zPos: number): {
    holder: THREE.Group;
    swivelGroup: THREE.Group;
    rollerMesh: THREE.Mesh;
  } {
    const holder = new THREE.Group();
    holder.position.set(0, 0, zPos);

    // 4 short brass standoffs between green chassis and chrome caster baseplate
    const standoffGeo = new THREE.CylinderGeometry(0.024, 0.024, 0.075, 6);
    const offsets: Array<[number, number]> = [
      [-0.14, -0.14],
      [0.14, -0.14],
      [-0.14, 0.14],
      [0.14, 0.14],
    ];
    for (const [ox, oz] of offsets) {
      const st = new THREE.Mesh(standoffGeo, brassMat);
      st.position.set(ox, CHASSIS_Y - 0.038, oz);
      holder.add(st);
    }

    // Chrome square mounting plate with 4 corner screws
    const baseY = CHASSIS_Y - 0.082;
    const chromePlate = new THREE.Mesh(
      new THREE.BoxGeometry(0.36, 0.018, 0.36),
      chromeMat
    );
    chromePlate.position.y = baseY;
    holder.add(chromePlate);

    // Swivel bearing ring
    const bearingRing = new THREE.Mesh(
      new THREE.CylinderGeometry(0.13, 0.11, 0.035, 24),
      chromeMat
    );
    bearingRing.position.y = baseY - 0.022;
    holder.add(bearingRing);

    // Swiveling fork + dark gray rubber roller
    const swivelGroup = new THREE.Group();
    swivelGroup.position.set(0, baseY - 0.035, 0);
    holder.add(swivelGroup);

    // Fork crown & two side arms trailing slightly backward
    const crown = new THREE.Mesh(
      new THREE.CylinderGeometry(0.105, 0.105, 0.02, 20),
      chromeMat
    );
    swivelGroup.add(crown);

    for (const fx of [-0.085, 0.085]) {
      const forkArm = new THREE.Mesh(
        new THREE.BoxGeometry(0.018, 0.19, 0.09),
        chromeMat
      );
      forkArm.position.set(fx, -0.085, -0.045);
      forkArm.rotation.x = 0.26;
      swivelGroup.add(forkArm);
    }

    // Dark gray rubber caster wheel (touching Y = 0)
    const rollerRadius = 0.145;
    const rollerGeo = new THREE.CylinderGeometry(
      rollerRadius,
      rollerRadius,
      0.13,
      28
    );
    rollerGeo.rotateZ(Math.PI / 2);
    const rollerMesh = new THREE.Mesh(rollerGeo, casterRubberMat);
    rollerMesh.position.set(0, -0.158, -0.068);
    rollerMesh.castShadow = true;
    swivelGroup.add(rollerMesh);

    // Chrome axle bolt
    const axle = new THREE.Mesh(
      new THREE.CylinderGeometry(0.025, 0.025, 0.2, 12).rotateZ(Math.PI / 2),
      chromeMat
    );
    axle.position.copy(rollerMesh.position);
    swivelGroup.add(axle);

    const forkHardware = hardware(swivelGroup);
    for (const side of [-1, 1]) {
      forkHardware.add(chromeMat, new THREE.CylinderGeometry(0.046, 0.046, 0.012, 20)
        .rotateZ(Math.PI / 2), side * 0.097, -0.158, -0.068);
      forkHardware.add(silverMetalMat, new THREE.CylinderGeometry(0.031, 0.031, 0.012, 6)
        .rotateZ(Math.PI / 2), side * 0.108, -0.158, -0.068);
      forkHardware.add(chromeMat, new THREE.TorusGeometry(0.105, 0.009, 8, 40)
        .rotateY(Math.PI / 2), side * 0.065, -0.158, -0.068);
    }
    forkHardware.finish();
    return { holder, swivelGroup, rollerMesh };
  }

  const frontC = buildSwivelCaster(0.72);
  frontCaster.add(frontC.holder);
  const rearC = buildSwivelCaster(-0.72);
  rearCaster.add(rearC.holder);

  // ============================================================================
  // 2. POWER & EXPANSION TIER (Battery 18650, Waveshare PCB, Antennas)
  // ============================================================================
  const EXP_PCB_Y = 0.68;

  // 4 Brass Hexagonal Standoffs between Chassis and Waveshare Expansion PCB
  const lowerStandoffHeight = EXP_PCB_Y - (CHASSIS_Y + 0.016);
  const lowerStandoffGeo = new THREE.CylinderGeometry(
    0.032,
    0.032,
    lowerStandoffHeight,
    6
  );
  const standoffCoords: Array<[number, number]> = [
    [-0.56, 0.42],
    [0.56, 0.42],
    [-0.56, -0.62],
    [0.56, -0.62],
  ];
  for (const [sx, sz] of standoffCoords) {
    const st = new THREE.Mesh(lowerStandoffGeo, brassMat);
    st.position.set(sx, CHASSIS_Y + 0.016 + lowerStandoffHeight / 2, sz);
    battery.add(st);
  }

  // Black 18650 Battery Holder Box + 3 Exposed Blue 18650 Cells
  const batBox = new THREE.Mesh(
    new THREE.BoxGeometry(0.76, 0.022, 0.66),
    matteBlackPlasticMat
  );
  batBox.position.set(0, CHASSIS_Y + 0.029, -0.1);
  batBox.castShadow = true;
  battery.add(batBox);

  const cellGeo = new THREE.CylinderGeometry(0.088, 0.088, 0.65, 24);
  cellGeo.rotateZ(Math.PI / 2);
  for (const cz of [-0.28, -0.1, 0.08]) {
    const cell = new THREE.Mesh(cellGeo, blue18650Mat);
    cell.position.set(0, CHASSIS_Y + 0.125, cz);
    battery.add(cell);
  }

  const tray = hardware(battery);
  for (const end of [-1, 1]) {
    tray.box(matteBlackPlasticMat, end * 0.36, 0.537, -0.1, 0.034, 0.18, 0.66);
    for (const z of [-0.28, -0.1, 0.08]) {
      tray.add(chromeMat, new THREE.CylinderGeometry(0.046, 0.046, 0.022, 16).rotateZ(Math.PI / 2),
        end * 0.335, 0.545, z);
    }
  }
  for (const z of [-0.405, -0.19, -0.01, 0.205]) {
    tray.box(matteBlackPlasticMat, 0, 0.502, z, 0.695, 0.087, 0.013);
  }
  tray.finish();

  // Waveshare Expansion PCB (Black PCB 124mm x 114mm)
  const expBoardMesh = new THREE.Mesh(
    new THREE.BoxGeometry(1.24, 0.024, 1.14),
    blackPcbMat
  );
  expBoardMesh.position.set(0, EXP_PCB_Y, -0.1);
  expBoardMesh.castShadow = true;
  expBoardMesh.receiveShadow = true;
  wavesharePcb.add(expBoardMesh);
  addBoardDetails(wavesharePcb, expBoardMesh,
    silverMetalMat, matteBlackPlasticMat, goldMat, whiteConnectorMat);
  const pcbHardware = hardware(wavesharePcb);
  for (const [x, z] of standoffCoords) {
    pcbHardware.screw(x, EXP_PCB_Y + 0.017, z, chromeMat, matteBlackPlasticMat);
  }
  pcbHardware.finish();

  // Rear Edge Components on Waveshare PCB: ON/OFF Switch, 0.91" OLED, 12.6V DC Jack, Status LEDs
  const switchHousing = new THREE.Mesh(
    new THREE.BoxGeometry(0.15, 0.055, 0.08),
    silverMetalMat
  );
  switchHousing.position.set(-0.38, EXP_PCB_Y + 0.032, -0.62);
  wavesharePcb.add(switchHousing);

  const powerSwitchKnob = new THREE.Mesh(
    new THREE.BoxGeometry(0.045, 0.045, 0.06),
    matteBlackPlasticMat
  );
  powerSwitchKnob.position.set(-0.4, EXP_PCB_Y + 0.042, -0.64);
  wavesharePcb.add(powerSwitchKnob);

  // 0.91 inch OLED Display with Dynamic Live CanvasTexture
  const oledCanvas = document.createElement('canvas');
  oledCanvas.width = 256;
  oledCanvas.height = 64;
  const oledCtx = oledCanvas.getContext('2d')!;
  const oledTexture = new THREE.CanvasTexture(oledCanvas);
  oledTexture.colorSpace = THREE.SRGBColorSpace;

  function updateOledScreen(telemetry: TelemetryData) {
    oledCtx.fillStyle = '#060b14';
    oledCtx.fillRect(0, 0, 256, 64);

    if (telemetry.rosStatus === 'STANDBY' && telemetry.batteryVoltage === 0) {
      oledCtx.strokeStyle = '#1e293b';
      oledCtx.strokeRect(2, 2, 252, 60);
      oledCtx.fillStyle = '#475569';
      oledCtx.font = 'bold 16px monospace';
      oledCtx.fillText('SYSTEM POWER OFF', 42, 38);
      oledTexture.needsUpdate = true;
      return;
    }

    oledCtx.strokeStyle = '#38bdf8';
    oledCtx.lineWidth = 2;
    oledCtx.strokeRect(2, 2, 252, 60);

    oledCtx.fillStyle = '#e0f2fe';
    oledCtx.font = 'bold 14px monospace';
    oledCtx.fillText(`IP: ${telemetry.ipAddress}`, 10, 19);
    oledCtx.fillStyle = '#76B900';
    oledCtx.fillText(
      `BAT: ${telemetry.batteryVoltage.toFixed(2)}V (${telemetry.batteryPercent}%)`,
      10,
      38
    );
    oledCtx.fillStyle = '#38bdf8';
    oledCtx.fillText(
      `ROS: ${telemetry.rosStatus} | ${telemetry.powerWatts.toFixed(1)}W`,
      10,
      55
    );
    oledTexture.needsUpdate = true;
  }

  const oledBezel = new THREE.Mesh(
    new THREE.BoxGeometry(0.32, 0.025, 0.11),
    matteBlackPlasticMat
  );
  oledBezel.position.set(-0.04, EXP_PCB_Y + 0.02, -0.61);
  wavesharePcb.add(oledBezel);

  const oledScreenMat = new THREE.MeshBasicMaterial({
    map: oledTexture,
  });
  const oledScreen = new THREE.Mesh(
    new THREE.PlaneGeometry(0.28, 0.075),
    oledScreenMat
  );
  oledScreen.rotation.x = -Math.PI / 2;
  oledScreen.position.set(-0.04, EXP_PCB_Y + 0.034, -0.61);
  wavesharePcb.add(oledScreen);

  // 12.6V DC Charge Barrel Jack at rear right
  const dcChargeJack = new THREE.Mesh(
    new THREE.BoxGeometry(0.11, 0.095, 0.14),
    matteBlackPlasticMat
  );
  dcChargeJack.position.set(0.28, EXP_PCB_Y + 0.055, -0.59);
  wavesharePcb.add(dcChargeJack);

  // LED Status Indicators on Waveshare PCB
  const ledMatGreen = new THREE.MeshStandardMaterial({
    color: 0x76b900,
    emissive: 0x76b900,
    emissiveIntensity: 1.8,
  });
  const ledMatBlue = new THREE.MeshStandardMaterial({
    color: 0x38bdf8,
    emissive: 0x38bdf8,
    emissiveIntensity: 1.5,
  });
  const led1 = new THREE.Mesh(
    new THREE.BoxGeometry(0.03, 0.018, 0.02),
    ledMatGreen
  );
  led1.position.set(0.46, EXP_PCB_Y + 0.02, -0.61);
  const led2 = new THREE.Mesh(
    new THREE.BoxGeometry(0.03, 0.018, 0.02),
    ledMatBlue
  );
  led2.position.set(0.51, EXP_PCB_Y + 0.02, -0.61);
  wavesharePcb.add(led1, led2);

  // Side Potentiometer / Audio Thumbwheel & Dual Speakers underneath
  const audioWheel = new THREE.Mesh(
    new THREE.CylinderGeometry(0.095, 0.095, 0.032, 24),
    matteBlackPlasticMat
  );
  audioWheel.position.set(-0.54, EXP_PCB_Y + 0.028, 0.34);
  wavesharePcb.add(audioWheel);

  for (const spkX of [-0.32, 0.32]) {
    const speaker = new THREE.Mesh(
      new THREE.CylinderGeometry(0.14, 0.14, 0.09, 24),
      matteBlackPlasticMat
    );
    speaker.position.set(spkX, EXP_PCB_Y - 0.055, 0.28);
    wavesharePcb.add(speaker);
  }

  // Dual SMA Connectors & Dual-Band Wi-Fi Antennas at Rear Corners
  for (const side of [-1, 1] as const) {
    const ax = side * 0.68;
    const az = -0.74;

    // Gold-plated brass SMA bulkhead connector & hex nut
    const smaBody = new THREE.Mesh(
      new THREE.CylinderGeometry(0.036, 0.036, 0.11, 12),
      goldMat
    );
    smaBody.position.set(ax, CHASSIS_Y + 0.035, az);
    smaConnectors.add(smaBody);

    const smaNut = new THREE.Mesh(
      new THREE.CylinderGeometry(0.052, 0.052, 0.024, 6),
      goldMat
    );
    smaNut.position.set(ax, CHASSIS_Y + 0.042, az);
    smaConnectors.add(smaNut);

    // Coaxial pig-tail cable looping from bottom of SMA bulkhead up to M.2 card
    const coaxCurve = new THREE.CatmullRomCurve3([
      new THREE.Vector3(ax, CHASSIS_Y - 0.02, az),
      new THREE.Vector3(ax * 0.85, CHASSIS_Y - 0.08, az - 0.12),
      new THREE.Vector3(ax * 0.45, EXP_PCB_Y + 0.06, -0.72),
      new THREE.Vector3(side * 0.12, EXP_PCB_Y + 0.18, -0.35),
    ]);
    const coaxMesh = new THREE.Mesh(
      new THREE.TubeGeometry(coaxCurve, 24, 0.009, 6, false),
      matteBlackPlasticMat
    );
    smaConnectors.add(coaxMesh);

    // Tall Tapered Matte-Black Wi-Fi Antenna (height up to 1.65 units = 165mm)
    const antGroup = new THREE.Group();
    antGroup.position.set(ax, CHASSIS_Y + 0.08, az);

    const antBase = new THREE.Mesh(
      new THREE.CylinderGeometry(0.046, 0.044, 0.22, 16),
      matteBlackPlasticMat
    );
    antBase.position.y = 0.11;
    antGroup.add(antBase);

    const antWhip = new THREE.Mesh(
      new THREE.CylinderGeometry(0.024, 0.044, 0.96, 16),
      matteBlackPlasticMat
    );
    antWhip.position.y = 0.7;
    antWhip.castShadow = true;
    antGroup.add(antWhip);

    const antTip = new THREE.Mesh(
      new THREE.SphereGeometry(0.024, 12, 12),
      matteBlackPlasticMat
    );
    antTip.position.y = 1.18;
    antGroup.add(antTip);

    const grip = hardware(antGroup);
    for (let i = 0; i < 24; i++) {
      const angle = i * Math.PI / 12;
      grip.add(matteBlackPlasticMat, new THREE.BoxGeometry(0.005, 0.077, 0.006).rotateY(angle),
        Math.sin(angle) * 0.046, 0.045, Math.cos(angle) * 0.046);
    }
    for (const height of [0.095, 0.185, 0.22, 1.085]) {
      const radius = height > 1 ? 0.027 : 0.047;
      grip.add(tireRubberMat, new THREE.CylinderGeometry(radius, radius, 0.009, 24), 0, height, 0);
    }
    grip.finish();
    antennas.add(antGroup);
  }

  // ============================================================================
  // 3. CENTRAL COMPUTING TIER (NVIDIA Jetson Nano, Ports, Heatsink & PWM Fan)
  // ============================================================================
  const JETSON_Y = 0.79;
  const LIDAR_BASE_Y = 1.085;

  // 4 Tall Brass Hexagonal Standoffs rising from Waveshare PCB up to Lidar baseplate
  const upperStandoffH = LIDAR_BASE_Y - EXP_PCB_Y;
  const upperStandoffGeo = new THREE.CylinderGeometry(
    0.032,
    0.032,
    upperStandoffH,
    6
  );
  const jetsonStandoffs: Array<[number, number]> = [
    [-0.48, 0.36],
    [0.48, 0.36],
    [-0.48, -0.46],
    [0.48, -0.46],
  ];
  for (const [sx, sz] of jetsonStandoffs) {
    const st = new THREE.Mesh(upperStandoffGeo, brassMat);
    st.position.set(sx, EXP_PCB_Y + upperStandoffH / 2, sz);
    jetsonNano.add(st);
  }

  // Jetson Nano Carrier Board PCB (100mm x 80mm)
  const jetsonPcb = new THREE.Mesh(
    new THREE.BoxGeometry(1.02, 0.022, 0.86),
    blackPcbMat
  );
  jetsonPcb.position.set(0, JETSON_Y, -0.05);
  jetsonPcb.castShadow = true;
  jetsonNano.add(jetsonPcb);
  addBoardDetails(jetsonNano, jetsonPcb,
    silverMetalMat, matteBlackPlasticMat, goldMat, whiteConnectorMat);

  // Left-Edge Metal I/O Port Cluster (x = -0.42):
  // DC Jack, Stacked HDMI/DP, 2x Dual USB 3.0 (Blue), RJ45 LAN, RESET/BOOT buttons
  const portX = -0.42;

  const socketMat = new THREE.MeshStandardMaterial({ color: 0x06080b, roughness: 0.9 });
  function addPortOpening(y: number, z: number, height: number, width: number, shellDepth: number) {
    const opening = new THREE.Mesh(
      new THREE.BoxGeometry(0.004, height, width),
      socketMat
    );
    opening.position.set(portX - shellDepth / 2 - 0.002, JETSON_Y + y, z);
    jetsonNano.add(opening);
  }

  // Round DC Power Jack (front-left)
  const nanoDcJack = new THREE.Mesh(
    new THREE.BoxGeometry(0.14, 0.11, 0.095),
    matteBlackPlasticMat
  );
  nanoDcJack.position.set(portX, JETSON_Y + 0.065, 0.31);
  jetsonNano.add(nanoDcJack);
  const jackRing = new THREE.Mesh(new THREE.TorusGeometry(0.032, 0.005, 8, 24), chromeMat);
  jackRing.rotation.y = Math.PI / 2;
  jackRing.position.set(portX - 0.071, JETSON_Y + 0.065, 0.31);
  jetsonNano.add(jackRing);

  // Stacked HDMI / DisplayPort metal housing
  const hdmiDpStack = new THREE.Mesh(
    new THREE.BoxGeometry(0.16, 0.155, 0.16),
    silverMetalMat
  );
  hdmiDpStack.position.set(portX, JETSON_Y + 0.088, 0.16);
  jetsonNano.add(hdmiDpStack);
  addPortOpening(0.052, 0.16, 0.042, 0.124, 0.16);
  addPortOpening(0.121, 0.16, 0.039, 0.13, 0.16);

  // 2x Dual-Stacked USB 3.0 Ports with Blue Inner Tongues
  for (const usbZ of [-0.01, -0.17]) {
    const usbShell = new THREE.Mesh(
      new THREE.BoxGeometry(0.16, 0.165, 0.135),
      silverMetalMat
    );
    usbShell.position.set(portX, JETSON_Y + 0.092, usbZ);
    jetsonNano.add(usbShell);

    for (const ty of [0.058, 0.125]) {
      addPortOpening(ty, usbZ, 0.052, 0.109, 0.16);
      const blueTongue = new THREE.Mesh(
        new THREE.BoxGeometry(0.008, 0.016, 0.095),
        usbBlueMat
      );
      blueTongue.position.set(portX - 0.085, JETSON_Y + ty, usbZ);
      jetsonNano.add(blueTongue);
    }
  }

  // Waveshare U-Shaped USB Bridge Adapter on Left Flank
  const uBridgeTex = createWaveshareBridgeTexture();
  const uBridgeMat = new THREE.MeshStandardMaterial({
    map: uBridgeTex,
    roughness: 0.4,
    metalness: 0.15,
  });
  const uBridge = new THREE.Mesh(
    new THREE.BoxGeometry(0.04, 0.19, 0.14),
    uBridgeMat
  );
  uBridge.position.set(portX - 0.095, (JETSON_Y + EXP_PCB_Y) / 2 + 0.03, -0.17);
  jetsonNano.add(uBridge);

  // RJ45 Gigabit Ethernet Port (rear-left)
  const rj45Shell = new THREE.Mesh(
    new THREE.BoxGeometry(0.17, 0.145, 0.16),
    silverMetalMat
  );
  rj45Shell.position.set(portX, JETSON_Y + 0.082, -0.34);
  jetsonNano.add(rj45Shell);
  addPortOpening(0.083, -0.34, 0.098, 0.127, 0.17);

  // Small RESET & BOOT buttons at rear-left edge
  for (const btnZ of [-0.46, -0.54]) {
    const btn = new THREE.Mesh(
      new THREE.BoxGeometry(0.045, 0.03, 0.045),
      whiteConnectorMat
    );
    btn.position.set(portX - 0.05, EXP_PCB_Y + 0.025, btnZ);
    jetsonNano.add(btn);
  }

  // Rear 40-Pin Color-Coded GPIO Header
  const gpioColors = [0xef4444, 0xfacc15, 0x22c55e, 0x3b82f6, 0x1e293b];
  const pinGeo = new THREE.CylinderGeometry(0.005, 0.005, 0.085, 6);
  for (let i = 0; i < 20; i++) {
    const pinX = -0.26 + i * 0.0254;
    const cMat = new THREE.MeshStandardMaterial({
      color: gpioColors[i % gpioColors.length],
      roughness: 0.5,
    });
    for (const rowZ of [-0.43, -0.455]) {
      const basePlastic = new THREE.Mesh(
        new THREE.BoxGeometry(0.022, 0.025, 0.022),
        cMat
      );
      basePlastic.position.set(pinX, JETSON_Y + 0.022, rowZ);
      jetsonNano.add(basePlastic);

      const goldPin = new THREE.Mesh(pinGeo, goldMat);
      goldPin.position.set(pinX, JETSON_Y + 0.05, rowZ);
      jetsonNano.add(goldPin);
    }
  }

  // Slotted Matte-Black Extruded Aluminum Heatsink in Center
  const heatsinkBase = new THREE.Mesh(
    new THREE.BoxGeometry(0.58, 0.04, 0.44),
    anodizedBlackHeatsinkMat
  );
  heatsinkBase.position.set(0.09, JETSON_Y + 0.06, -0.02);
  jetsonNano.add(heatsinkBase);

  for (let f = 0; f < 9; f++) {
    const finZ = -0.21 + f * 0.048;
    const fin = new THREE.Mesh(
      new THREE.BoxGeometry(0.58, 0.14, 0.018),
      anodizedBlackHeatsinkMat
    );
    fin.position.set(0.09, JETSON_Y + 0.14, finZ);
    fin.castShadow = true;
    jetsonNano.add(fin);
  }

  // 40mm Square Black PWM Cooling Fan on Top of Heatsink + 4 Corner Screws
  const fanY = JETSON_Y + 0.262;
  const fanFrame = new THREE.Mesh(
    fanHousingGeometry(),
    matteBlackPlasticMat
  );
  fanFrame.position.set(0.09, fanY, -0.02);
  jetsonNano.add(fanFrame);

  for (const [fx, fz] of [
    [-0.16, -0.16],
    [0.16, -0.16],
    [-0.16, 0.16],
    [0.16, 0.16],
  ]) {
    const fScrew = new THREE.Mesh(screwHeadGeo, chromeMat);
    fScrew.position.set(0.09 + fx, fanY + 0.048, -0.02 + fz);
    jetsonNano.add(fScrew);
  }

  // Rotating Fan Impeller (Hub + 7 Blades)
  const fanImpeller = new THREE.Group();
  fanImpeller.position.set(0.09, fanY + 0.01, -0.02);
  jetsonNano.add(fanImpeller);

  const fanHub = new THREE.Mesh(
    new THREE.CylinderGeometry(0.085, 0.085, 0.075, 20),
    matteBlackPlasticMat
  );
  fanImpeller.add(fanHub);

  const bladeGeo = fanBladeGeometry();
  for (let b = 0; b < 7; b++) {
    const ba = (b / 7) * Math.PI * 2;
    const blade = new THREE.Mesh(bladeGeo, matteBlackPlasticMat);
    blade.rotation.y = -ba;
    fanImpeller.add(blade);
  }

  // 3-Color PWM Fan Wires (Red, Yellow, Black) looping around the left flank
  const wireDefs = [
    { color: 0xef4444, dy: 0.015 },
    { color: 0xfacc15, dy: 0.0 },
    { color: 0x1e293b, dy: -0.015 },
  ];
  for (const wd of wireDefs) {
    const wCurve = new THREE.CatmullRomCurve3([
      new THREE.Vector3(0.09, fanY, -0.22),
      new THREE.Vector3(-0.36, fanY - 0.03 + wd.dy, -0.32),
      new THREE.Vector3(-0.52, JETSON_Y + 0.14 + wd.dy, -0.05),
      new THREE.Vector3(-0.34, JETSON_Y + 0.05, 0.12),
    ]);
    const wMesh = new THREE.Mesh(
      new THREE.TubeGeometry(wCurve, 24, 0.0085, 6, false),
      new THREE.MeshStandardMaterial({ color: wd.color, roughness: 0.45 })
    );
    jetsonNano.add(wMesh);
  }

  // ============================================================================
  // 4. FRONT WIDE-ANGLE CSI CAMERA ASSEMBLY (Bracket, IMX219 PCB & AWM Ribbon)
  // ============================================================================
  const camBracketGroup = new THREE.Group();

  // Base flange bolted to nose of green chassis
  const camBaseFlange = new THREE.Mesh(
    new THREE.BoxGeometry(0.32, 0.024, 0.18),
    greenChassisMat
  );
  camBaseFlange.position.set(0, CHASSIS_Y + 0.028, 0.86);
  camBracketGroup.add(camBaseFlange);

  // Curved / angled green upright stalk
  const stalkGeo = new THREE.BoxGeometry(0.28, 0.506, 0.026);
  const camStalk = new THREE.Mesh(stalkGeo, greenChassisMat);
  camStalk.position.set(0, CHASSIS_Y + 0.27, 0.82);
  camStalk.rotation.x = 0.12;
  camStalk.castShadow = true;
  camBracketGroup.add(camStalk);

  // Tilt neck with 2 knurled silver/brass thumb screws
  const neckY = JETBOT.cameraAxis;
  const neckZ = JETBOT.width / 2 - 0.194 - 0.02;
  for (const nx of [-0.16, 0.16]) {
    const thumbScrew = new THREE.Mesh(
      new THREE.CylinderGeometry(0.028, 0.028, 0.065, 16).rotateZ(Math.PI / 2),
      brassMat
    );
    thumbScrew.position.set(nx, neckY, neckZ);
    camBracketGroup.add(thumbScrew);
  }

  // Camera Tilt Carrier + Square Black IMX219 PCB (25mm x 24mm)
  const camModuleGroup = new THREE.Group();
  camModuleGroup.position.set(0, neckY, neckZ + 0.02);
  camBracketGroup.add(camModuleGroup);

  const camPcb = new THREE.Mesh(
    new THREE.BoxGeometry(0.26, 0.26, 0.022),
    blackPcbMat
  );
  camModuleGroup.add(camPcb);

  const cameraHardware = hardware(camModuleGroup);
  cameraHardware.box(whiteConnectorMat, 0, 0.119, 0.023, 0.184, 0.032, 0.027);
  cameraHardware.box(matteBlackPlasticMat, 0, 0.107, 0.04, 0.191, 0.012, 0.015);
  for (let i = -7; i <= 7; i++) {
    cameraHardware.box(goldMat, i * 0.011, 0.093, 0.014, 0.006, 0.021, 0.006);
  }
  for (const side of [-1, 1]) {
    cameraHardware.box(greenChassisMat, side * 0.14, -0.033, -0.027, 0.014, 0.153, 0.071);
    for (let i = -2; i <= 2; i++) {
      cameraHardware.box(silverMetalMat, side * 0.105, i * 0.026, 0.016, 0.026, 0.013, 0.01);
    }
  }
  for (let i = 0; i < 4; i++) {
    cameraHardware.add(matteBlackPlasticMat, new THREE.TorusGeometry(0.068, 0.004, 6, 32),
      0, 0, 0.068 + i * 0.012);
  }
  cameraHardware.finish();

  // 4 Corner Black M2 Screws on Camera PCB
  for (const [cx, cy] of [
    [-0.1, -0.1],
    [0.1, -0.1],
    [-0.1, 0.1],
    [0.1, 0.1],
  ]) {
    const cs = new THREE.Mesh(
      new THREE.CylinderGeometry(0.016, 0.016, 0.02, 10).rotateX(Math.PI / 2),
      matteBlackPlasticMat
    );
    cs.position.set(cx, cy, 0.015);
    camModuleGroup.add(cs);
  }

  // Wide-Angle 160° Fisheye Lens Barrel & Optical Glass Element
  const lensBase = new THREE.Mesh(
    new THREE.BoxGeometry(0.14, 0.14, 0.05),
    matteBlackPlasticMat
  );
  lensBase.position.z = 0.03;
  camModuleGroup.add(lensBase);

  const lensBarrel = new THREE.Mesh(
    new THREE.CylinderGeometry(0.068, 0.062, 0.09, 24).rotateX(Math.PI / 2),
    anodizedBlackHeatsinkMat
  );
  lensBarrel.position.z = 0.085;
  camModuleGroup.add(lensBarrel);

  const lensHood = new THREE.Mesh(
    new THREE.CylinderGeometry(0.082, 0.068, 0.045, 24).rotateX(Math.PI / 2),
    anodizedBlackHeatsinkMat
  );
  lensHood.position.z = 0.135;
  camModuleGroup.add(lensHood);

  const glassLensMat = new THREE.MeshPhysicalMaterial({
    color: 0x0f172a,
    metalness: 0.15,
    roughness: 0.05,
    clearcoat: 1.0,
    clearcoatRoughness: 0.05,
    reflectivity: 0.95,
  });
  const glassElement = new THREE.Mesh(
    new THREE.SphereGeometry(0.062, 24, 16, 0, Math.PI * 2, 0, Math.PI * 0.45),
    glassLensMat
  );
  glassElement.rotation.x = Math.PI / 2;
  glassElement.position.z = 0.132;
  camModuleGroup.add(glassElement);

  // First-Person View (FPV) Camera Anchor right at the lens
  const fpvCameraAnchor = new THREE.Object3D();
  fpvCameraAnchor.position.set(0, 0, 0.17);
  camModuleGroup.add(fpvCameraAnchor);

  // Smooth Curved White/Blue AWM 20706 Ribbon Cable from Top of Camera to CSI Slot
  const ribbonTex = createRibbonCableTexture(maxAnisotropy);
  const ribbonMat = new THREE.MeshStandardMaterial({
    map: ribbonTex,
    roughness: 0.45,
    metalness: 0.05,
    side: THREE.DoubleSide,
  });

  const ribbonCurve = new THREE.CatmullRomCurve3([
    new THREE.Vector3(0, neckY + 0.12, neckZ + 0.01),
    new THREE.Vector3(0, neckY + 0.34, neckZ - 0.06),
    new THREE.Vector3(0, neckY + 0.28, 0.62),
    new THREE.Vector3(0, JETSON_Y + 0.14, 0.44),
    new THREE.Vector3(0, JETSON_Y + 0.03, 0.34),
  ]);

  // Build custom flat ribbon BufferGeometry along ribbonCurve
  const ribbonSamples = 48;
  const ribbonWidth = 0.165;
  const rPositions: number[] = [];
  const rUvs: number[] = [];
  const rIndices: number[] = [];
  const curvePts = ribbonCurve.getPoints(ribbonSamples);

  for (let i = 0; i <= ribbonSamples; i++) {
    const p = curvePts[i];
    const v = i / ribbonSamples;
    rPositions.push(p.x - ribbonWidth / 2, p.y, p.z);
    rPositions.push(p.x + ribbonWidth / 2, p.y, p.z);
    rUvs.push(0, v, 1, v);
    if (i < ribbonSamples) {
      const a = i * 2;
      const b = i * 2 + 1;
      const c = (i + 1) * 2;
      const d = (i + 1) * 2 + 1;
      rIndices.push(a, b, c, b, d, c);
    }
  }

  const ribbonGeo = new THREE.BufferGeometry();
  ribbonGeo.setAttribute(
    'position',
    new THREE.Float32BufferAttribute(rPositions, 3)
  );
  ribbonGeo.setAttribute('uv', new THREE.Float32BufferAttribute(rUvs, 2));
  ribbonGeo.setIndex(rIndices);
  ribbonGeo.computeVertexNormals();

  const ribbonMesh = new THREE.Mesh(ribbonGeo, ribbonMat);
  ribbonMesh.castShadow = true;
  camBracketGroup.add(ribbonMesh);

  cameraAssy.add(camBracketGroup);

  // ============================================================================
  // 5. TOP LASER SENSOR TIER (RPLIDAR A1, 4 Black Standoffs, Stepper & Belt)
  // ============================================================================
  // U-shaped support with a cutout for the fan
  const lowerLidarPlate = new THREE.Mesh(
    lidarSupportGeometry(),
    matteBlackPlasticMat
  );
  lowerLidarPlate.position.set(0, LIDAR_BASE_Y, -0.05);
  lowerLidarPlate.castShadow = true;
  lowerLidarPlate.receiveShadow = true;
  rplidarAssy.add(lowerLidarPlate);
  const deckFastener = new THREE.CylinderGeometry(0.021, 0.021, 0.012, 12);
  for (const [x, z] of jetsonStandoffs) {
    const screw = new THREE.Mesh(deckFastener, chromeMat);
    screw.position.set(x, LIDAR_BASE_Y + 0.018, z);
    rplidarAssy.add(screw);
  }

  // 4 Matte-Black Hexagonal Standoffs supporting the RPLIDAR upper deck
  const LIDAR_DECK_Y = 1.38;
  const blackStandoffH = LIDAR_DECK_Y - LIDAR_BASE_Y;
  const blackStandoffGeo = new THREE.CylinderGeometry(
    0.028,
    0.028,
    blackStandoffH,
    6
  );
  const lidarStandoffCoords: Array<[number, number]> = [
    [-0.36, 0.32],
    [0.36, 0.32],
    [-0.28, -0.34],
    [0.28, -0.34],
  ];
  for (const [lx, lz] of lidarStandoffCoords) {
    const bst = new THREE.Mesh(blackStandoffGeo, matteBlackPlasticMat);
    bst.position.set(lx, LIDAR_BASE_Y + blackStandoffH / 2, lz);
    rplidarAssy.add(bst);
  }

  // Teardrop-shaped Black Upper RPLIDAR Chassis Plate (with rear extension for pulley)
  const lidarDeckShape = new THREE.Shape();
  lidarDeckShape.absarc(0, 0.05, 0.42, -0.3, Math.PI + 0.3, false);
  lidarDeckShape.lineTo(-0.24, -0.42);
  lidarDeckShape.absarc(0, -0.36, 0.24, Math.PI, Math.PI * 2, false);
  lidarDeckShape.closePath();

  const lidarDeckGeo = new THREE.ExtrudeGeometry(lidarDeckShape, {
    depth: 0.032,
    bevelEnabled: true,
    bevelThickness: 0.004,
    bevelSize: 0.004,
    bevelSegments: 2,
  });
  lidarDeckGeo.rotateX(Math.PI / 2);
  const lidarDeckMesh = new THREE.Mesh(lidarDeckGeo, matteBlackPlasticMat);
  lidarDeckMesh.position.set(0, LIDAR_DECK_Y + 0.016, 0);
  lidarDeckMesh.castShadow = true;
  rplidarAssy.add(lidarDeckMesh);

  // Rotating RPLIDAR A1 Cylindrical Turret Head (center Z = +0.05)
  const rplidarTurret = new THREE.Group();
  const TURRET_RADIUS = 0.38;
  const turretBaseY = LIDAR_DECK_Y + 0.02;
  const TURRET_HEIGHT = JETBOT.lidarTop - turretBaseY;
  rplidarTurret.position.set(0, turretBaseY, JETBOT.lidarCenterZ);
  rplidarAssy.add(rplidarTurret);

  const turretTopTex = createRplidarTopTexture(maxAnisotropy);
  const turretTopMat = new THREE.MeshStandardMaterial({
    map: turretTopTex,
    roughness: 0.55,
    metalness: 0.15,
  });

  const turretBody = new THREE.Mesh(
    new THREE.CylinderGeometry(
      TURRET_RADIUS,
      TURRET_RADIUS,
      TURRET_HEIGHT,
      40
    ),
    [matteBlackPlasticMat, turretTopMat, matteBlackPlasticMat]
  );
  turretBody.position.y = TURRET_HEIGHT / 2;
  turretBody.castShadow = true;
  rplidarTurret.add(turretBody);

  const retainingRing = new THREE.Mesh(
    new THREE.TorusGeometry(TURRET_RADIUS, 0.006, 8, 64),
    anodizedBlackHeatsinkMat
  );
  retainingRing.rotation.x = Math.PI / 2;
  retainingRing.position.y = 0.045;
  rplidarTurret.add(retainingRing);

  const cap = hardware(rplidarTurret);
  for (let i = 0; i < 3; i++) {
    const angle = (2 * Math.PI * i) / 3;
    const x = Math.sin(angle) * 0.308;
    const z = Math.cos(angle) * 0.308;
    cap.add(socketMat, new THREE.CylinderGeometry(0.033, 0.033, 0.002, 20), x, TURRET_HEIGHT, z);
    cap.screw(x, TURRET_HEIGHT + 0.002, z, anodizedBlackHeatsinkMat, socketMat);
  }
  cap.add(anodizedBlackHeatsinkMat,
    new THREE.TorusGeometry(0.161, 0.003, 6, 56).rotateX(Math.PI / 2), 0, TURRET_HEIGHT, 0);
  cap.add(socketMat, new THREE.CylinderGeometry(0.054, 0.054, 0.008, 24).rotateZ(Math.PI / 2),
    TURRET_RADIUS - 0.002, JETBOT.lidarAxis - turretBaseY, 0);
  cap.finish();

  // Optical Laser Window Cavity & Violet-Coated Receiver Lens on Turret Side
  const windowBezel = new THREE.Mesh(
    new THREE.CylinderGeometry(TURRET_RADIUS + 0.002, TURRET_RADIUS + 0.002,
      0.108, 16, 1, true, -0.27, 0.54),
    new THREE.MeshStandardMaterial({ color: 0x090a0d, roughness: 0.8 })
  );
  windowBezel.position.set(0, JETBOT.lidarAxis - turretBaseY, 0);
  rplidarTurret.add(windowBezel);

  const lensSurround = new THREE.Mesh(new THREE.TorusGeometry(0.039, 0.005, 8, 28), socketMat);
  lensSurround.position.set(0, JETBOT.lidarAxis - turretBaseY, TURRET_RADIUS + 0.003);
  rplidarTurret.add(lensSurround);
  const laserLens = new THREE.Mesh(
    new THREE.SphereGeometry(0.032, 16, 16),
    new THREE.MeshPhysicalMaterial({
      color: 0x10142a,
      emissive: 0x0b1023,
      emissiveIntensity: 0.18,
      roughness: 0.1,
      metalness: 0.2,
      clearcoat: 0.15,
    })
  );
  laserLens.scale.z = 0.24;
  laserLens.position.set(0, JETBOT.lidarAxis - turretBaseY, TURRET_RADIUS);
  rplidarTurret.add(laserLens);

  const controller = hardware(rplidarAssy);
  controller.box(greenChassisMat, 0, LIDAR_DECK_Y - 0.058, 0.04, 0.55, 0.014, 0.37);
  controller.box(whiteConnectorMat, 0.21, LIDAR_DECK_Y - 0.081, -0.092, 0.09, 0.038, 0.066);
  for (let i = 0; i < 7; i++) {
    controller.box(silverMetalMat, -0.2 + i * 0.055, LIDAR_DECK_Y - 0.076, 0.16, 0.032, 0.022, 0.045);
  }
  controller.finish();

  // Keep the driven pulley clear of the rotating cap.
  const pulleyZ = -0.46;
  const stepperMotor = new THREE.Mesh(
    new THREE.CylinderGeometry(0.14, 0.14, 0.13, 24),
    silverMetalMat
  );
  stepperMotor.position.set(0, LIDAR_DECK_Y - 0.065, pulleyZ);
  rplidarAssy.add(stepperMotor);

  const rplidarPulley = new THREE.Group();
  rplidarPulley.position.set(0, LIDAR_DECK_Y + 0.038, pulleyZ);
  rplidarAssy.add(rplidarPulley);

  const pulleyDisk = new THREE.Mesh(
    new THREE.CylinderGeometry(0.095, 0.095, 0.042, 24),
    matteBlackPlasticMat
  );
  rplidarPulley.add(pulleyDisk);

  const pulleyHub = new THREE.Mesh(new THREE.CylinderGeometry(0.03, 0.03, 0.017, 18), anodizedBlackHeatsinkMat);
  pulleyHub.position.y = 0.029;
  rplidarPulley.add(pulleyHub);

  // External tangent angle of the two belt grooves.
  const tangent = Math.asin((TURRET_RADIUS + 0.008 - 0.098) / (JETBOT.lidarCenterZ - pulleyZ));
  const beltPts: THREE.Vector3[] = [];
  const beltY = LIDAR_DECK_Y + 0.038;
  // Front arc around turret
  for (let i = 0; i <= 24; i++) {
    const a = -tangent + (i / 24) * (Math.PI + 2 * tangent);
    beltPts.push(
      new THREE.Vector3(
        Math.cos(a) * (TURRET_RADIUS + 0.008),
        beltY,
        0.05 + Math.sin(a) * (TURRET_RADIUS + 0.008)
      )
    );
  }
  // Rear arc around pulley
  for (let i = 0; i <= 14; i++) {
    const a = Math.PI + tangent + (i / 14) * (Math.PI - 2 * tangent);
    beltPts.push(
      new THREE.Vector3(
        Math.cos(a) * 0.098,
        beltY,
        pulleyZ + Math.sin(a) * 0.098
      )
    );
  }
  const beltCurve = new THREE.CatmullRomCurve3(beltPts, true);
  const beltMesh = new THREE.Mesh(
    new THREE.TubeGeometry(beltCurve, 64, 0.012, 8, true),
    tireRubberMat
  );
  rplidarAssy.add(beltMesh);

  // Multi-Colored Lidar Signal Cable plugging down into Expansion PCB
  const lidarCableCurve = new THREE.CatmullRomCurve3([
    new THREE.Vector3(0.29, 1.214, -0.104),
    new THREE.Vector3(0.42, LIDAR_BASE_Y - 0.05, -0.15),
    new THREE.Vector3(0.56, EXP_PCB_Y + 0.03, -0.22),
  ]);
  const lidarCable = new THREE.Mesh(
    new THREE.TubeGeometry(lidarCableCurve, 20, 0.015, 8, false),
    matteBlackPlasticMat
  );
  rplidarAssy.add(lidarCable);

  for (const [i, wire] of wireDefs.entries()) {
    const offset = (i - 1) * 0.014;
    const lead = new THREE.CatmullRomCurve3([
      new THREE.Vector3(0.21 + offset, LIDAR_DECK_Y - 0.08, -0.092),
      new THREE.Vector3(0.29 + offset, 1.214, -0.104),
      new THREE.Vector3(0.31 + offset * 0.4, 1.18, -0.11),
    ]);
    rplidarAssy.add(new THREE.Mesh(new THREE.TubeGeometry(lead, 14, 0.006, 6),
      new THREE.MeshStandardMaterial({ color: wire.color })));
  }

  // Lidar Origin Anchor for 360-degree Raycaster scanning
  const lidarOriginAnchor = new THREE.Object3D();
  lidarOriginAnchor.position.set(0, JETBOT.lidarAxis, JETBOT.lidarCenterZ);
  rplidarAssy.add(lidarOriginAnchor);

  return {
    root,
    groups: {
      chassis,
      motors,
      leftWheel,
      rightWheel,
      frontCaster,
      rearCaster,
      smaConnectors,
      battery,
      wavesharePcb,
      antennas,
      jetsonNano,
      cameraAssy,
      rplidarAssy,
    },
    animatable: {
      leftWheelSpin: leftW.spinGroup,
      rightWheelSpin: rightW.spinGroup,
      frontCasterSwivel: frontC.swivelGroup,
      frontCasterRoller: frontC.rollerMesh,
      rearCasterSwivel: rearC.swivelGroup,
      rearCasterRoller: rearC.rollerMesh,
      fanImpeller,
      rplidarTurret,
      rplidarPulley,
      powerSwitchKnob,
      ledIndicators: [led1, led2],
    },
    fpvCameraAnchor,
    lidarOriginAnchor,
    updateOledScreen,
  };
}
