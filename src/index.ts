import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import * as xb from 'xrblocks';

import { buildJetBotModel, type JetBotModelHandles } from './jetbotModel';
import {
  stepDifferentialDrive,
  computeExplodedOffsets,
  computeAssemblyStepState,
  computeTelemetry,
  type RobotPose,
  type ObstacleBox,
  type DriveInput,
} from './kinematics';
import {
  JETBOT_HOTSPOTS,
  ASSEMBLY_STEPS,
  WIRING_NODES,
  WIRING_EDGES,
  REAL_PHOTO_GALLERY,
  type HotspotSpec,
} from './data';
import { gsap } from './gsapCompat';
import {
  buildAprilTagMazeScene,
  MAZE_START_POSE,
  ROOM_HALF_M,
  type AprilTagMazeSceneHandles,
  type AprilTagBoard,
  type MazeObstacle,
} from './apriltagMazeScene';
import {
  AprilTagNavigator,
  CAMERA_INTRINSICS,
  stepMazePose,
} from './apriltagNavigator';
import {
  BotCodeExecutor,
  parseBotCode,
  CODE_PRESET_SQUARE,
  CODE_PRESET_TRIANGLE,
  CODE_PRESET_STAR,
} from './botCodeDrawer';

type AppMode = 'showroom' | 'assembly' | 'simulator' | 'telemetry' | 'apriltag';

// Detect software WebGL (SwiftShader / llvmpipe) per threejs skill
const isSoftwareGl = (() => {
  try {
    const probeCanvas = document.createElement('canvas');
    const gl = probeCanvas.getContext('webgl2') || probeCanvas.getContext('webgl');
    if (!gl) return true;
    const ext = gl.getExtension('WEBGL_debug_renderer_info');
    const param = ext ? ext.UNMASKED_RENDERER_WEBGL : gl.RENDERER;
    const gpu = String(gl.getParameter(param));
    gl.getExtension('WEBGL_lose_context')?.loseContext();
    return /SwiftShader|llvmpipe|softpipe|Software|Basic Render/i.test(gpu);
  } catch {
    return false;
  }
})();

// Pre-allocated scratch math objects (Zero GC in render loop)
const _projVec = new THREE.Vector3();
const _lidarOriginWorld = new THREE.Vector3();
const _rayDir = new THREE.Vector3();
const _fpvWorldPos = new THREE.Vector3();
const _fpvWorldQuat = new THREE.Quaternion();
const _fpvLookDir = new THREE.Vector3();

/**
 * XR Blocks Script class wrapping the JetBot 3D Digital Twin & ROS SLAM Simulator.
 */
export class JetBotStudioScript extends xb.Script {
  public jetbotHandles?: JetBotModelHandles;

  init(): void {
    this.add(new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 1.4));
  }
}

class JetBotWebApp {
  private mode: AppMode = 'showroom';
  private scene!: THREE.Scene;
  private camera!: THREE.PerspectiveCamera;
  private fpvCamera!: THREE.PerspectiveCamera;
  private renderer!: THREE.WebGLRenderer;
  private fpvRenderer?: THREE.WebGLRenderer;
  private controls!: OrbitControls;

  private jetbot!: JetBotModelHandles;
  private customGltfGroup?: THREE.Group;
  private contactShadow!: THREE.Mesh;

  // Arena & Lidar Raycasting
  private arenaGroup!: THREE.Group;
  private obstacleMeshes: THREE.Mesh[] = [];
  private obstacles: ObstacleBox[] = [];
  private lidarLinesMesh!: THREE.LineSegments;
  private lidarPointsMesh!: THREE.Points;
  private readonly scanRay = new THREE.Ray();
  private readonly scanHit = new THREE.Vector3();
  private readonly scanBounds = new Map<THREE.Mesh, THREE.Box3>();
  private lastRadarUpdate = -Infinity;
  private lidarRaysCount = 90;
  private lidarDistances: Float32Array;

  // Application State
  private activeHotspotId = 1;
  private activeAssemblyStep = 7;
  private explodedFactor = 0;
  private targetExplodedFactor = 0;
  private autoRotate = false;
  private lidarTierVisible = true;
  private lidarScanEnabled = true;
  private autopilotEnabled = false;
  private powerOn = true;
  private simulatedLoadActive = false;
  private selectedWiringNodeId = 'jetson';

  private pose: RobotPose = {
    x: 0,
    z: 0,
    heading: 0,
    leftWheelAngle: 0,
    rightWheelAngle: 0,
    casterSwivelAngle: 0,
    casterRollAngle: 0,
    leftRpm: 0,
    rightRpm: 0,
    linearVelocity: 0,
    angularVelocity: 0,
  };

  private heldKeys = new Set<string>();
  private virtualDrive: DriveInput = { throttle: 0, steering: 0, speedMultiplier: 1.0 };
  private clock = new THREE.Clock();
  private elapsedTotal = 0;
  private frameCounter = 0;

  private hotspotPinEls = new Map<number, HTMLButtonElement>();

  // Mode 05: AprilTag Maze, Perception, Drag-and-Drop & Shared Code-to-Trajectory Drawer
  private mazeScene!: AprilTagMazeSceneHandles;
  private mazeNavigator = new AprilTagNavigator();
  private codeExecutor = new BotCodeExecutor();
  private apriltagFpvCamera!: THREE.PerspectiveCamera;
  private apriltagFpvRenderer?: THREE.WebGLRenderer;
  private fullHudHidden = false;
  private dragPointerNdc = new THREE.Vector2();
  private dragPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
  private dragIntersect = new THREE.Vector3();
  private dragRaycaster = new THREE.Raycaster();
  private activeDragTarget:
    | { kind: 'apriltag'; board: AprilTagBoard }
    | { kind: 'obstacle'; obstacle: MazeObstacle }
    | null = null;
  private selectedTagBoard: AprilTagBoard | null = null;

  constructor() {
    this.lidarDistances = new Float32Array(this.lidarRaysCount).fill(8.0);
    this.initThreeScene();
    this.buildArenaAndLidarVisuals();
    this.initAprilTagMazeAndCodeDrawer();
    this.initUI();
    this.selectHotspot(1, false);
    this.exposeDebugHook();
    this.startRenderLoop();
  }

  private initThreeScene(): void {
    const container = document.getElementById('canvas-container')!;

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x090c10);
    this.scene.fog = new THREE.FogExp2(0x090c10, 0.032);

    this.camera = new THREE.PerspectiveCamera(
      42,
      window.innerWidth / window.innerHeight,
      0.05,
      120
    );
    this.camera.position.set(-2.35, 1.85, 2.55);

    this.fpvCamera = new THREE.PerspectiveCamera(110, 240 / 150, 0.05, 45);
    const vfovDeg =
      (2 * Math.atan(CAMERA_INTRINSICS.height / (2 * CAMERA_INTRINSICS.fy)) * 180) /
      Math.PI;
    this.apriltagFpvCamera = new THREE.PerspectiveCamera(
      vfovDeg,
      CAMERA_INTRINSICS.width / CAMERA_INTRINSICS.height,
      0.02,
      16
    );

    this.renderer = new THREE.WebGLRenderer({
      antialias: !isSoftwareGl,
      powerPreference: 'high-performance',
    });
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.15;
    this.renderer.setPixelRatio(isSoftwareGl ? 1 : Math.min(window.devicePixelRatio, 2));
    this.renderer.setSize(window.innerWidth, window.innerHeight);
    this.renderer.shadowMap.enabled = !isSoftwareGl;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    container.appendChild(this.renderer.domElement);

    // Studio Environment Reflection (RoomEnvironment + PMREMGenerator)
    const pmremGenerator = new THREE.PMREMGenerator(this.renderer);
    this.scene.environment = pmremGenerator.fromScene(
      new RoomEnvironment(),
      0.04
    ).texture;
    pmremGenerator.dispose();

    // 3-Point Studio Lighting Rig
    const hemiLight = new THREE.HemisphereLight(0xe0f2fe, 0x111827, 1.35);
    this.scene.add(hemiLight);

    const keyLight = new THREE.DirectionalLight(0xfffbeb, 2.4);
    keyLight.position.set(4.5, 7.5, 5.0);
    keyLight.castShadow = !isSoftwareGl;
    keyLight.shadow.mapSize.set(1024, 1024);
    keyLight.shadow.camera.near = 0.5;
    keyLight.shadow.camera.far = 25;
    const d = 6;
    keyLight.shadow.camera.left = -d;
    keyLight.shadow.camera.right = d;
    keyLight.shadow.camera.top = d;
    keyLight.shadow.camera.bottom = -d;
    keyLight.shadow.bias = -0.0005;
    keyLight.shadow.normalBias = 0.02;
    this.scene.add(keyLight);

    const fillLight = new THREE.DirectionalLight(0x93c5fd, 1.1);
    fillLight.position.set(-5.0, 3.5, -3.5);
    this.scene.add(fillLight);

    const rimLight = new THREE.DirectionalLight(0x76b900, 0.95);
    rimLight.position.set(0, 4.0, -5.5);
    this.scene.add(rimLight);

    // OrbitControls
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = !isSoftwareGl;
    this.controls.dampingFactor = 0.06;
    this.controls.target.set(0, 0.78, 0);
    this.controls.minDistance = 0.85;
    this.controls.maxDistance = 18;
    this.controls.maxPolarAngle = Math.PI * 0.495;
    this.controls.update();

    // Cancel scripted camera tweens when user manually drags OrbitControls
    this.controls.addEventListener('start', () => {
      gsap.killTweensOf(this.camera.position);
      gsap.killTweensOf(this.controls.target);
    });

    // Build Procedural NVIDIA JetBot Model
    const maxAniso = this.renderer.capabilities.getMaxAnisotropy();
    this.jetbot = buildJetBotModel(maxAniso);
    this.scene.add(this.jetbot.root);

    // Soft Radial Contact Shadow Disc underneath Robot
    const shadowCanvas = document.createElement('canvas');
    shadowCanvas.width = 128;
    shadowCanvas.height = 128;
    const sCtx = shadowCanvas.getContext('2d')!;
    const grad = sCtx.createRadialGradient(64, 64, 10, 64, 64, 60);
    grad.addColorStop(0, 'rgba(0, 0, 0, 0.75)');
    grad.addColorStop(0.65, 'rgba(0, 0, 0, 0.28)');
    grad.addColorStop(1, 'rgba(0, 0, 0, 0)');
    sCtx.fillStyle = grad;
    sCtx.fillRect(0, 0, 128, 128);
    const shadowTex = new THREE.CanvasTexture(shadowCanvas);

    this.contactShadow = new THREE.Mesh(
      new THREE.PlaneGeometry(2.7, 2.7).rotateX(-Math.PI / 2),
      new THREE.MeshBasicMaterial({
        map: shadowTex,
        transparent: true,
        depthWrite: false,
        opacity: 0.75,
      })
    );
    this.contactShadow.position.y = 0.004;
    this.scene.add(this.contactShadow);

    window.addEventListener('resize', () => {
      this.camera.aspect = window.innerWidth / window.innerHeight;
      this.camera.updateProjectionMatrix();
      this.renderer.setSize(window.innerWidth, window.innerHeight);
    });
  }

  private buildArenaAndLidarVisuals(): void {
    this.arenaGroup = new THREE.Group();
    this.scene.add(this.arenaGroup);

    // Studio Floor & Technical Grid
    const floorMesh = new THREE.Mesh(
      new THREE.PlaneGeometry(32, 32).rotateX(-Math.PI / 2),
      new THREE.MeshStandardMaterial({
        color: 0x0b0f17,
        roughness: 0.85,
        metalness: 0.15,
      })
    );
    floorMesh.position.y = -0.005;
    floorMesh.receiveShadow = true;
    this.arenaGroup.add(floorMesh);

    const gridHelper = new THREE.GridHelper(28, 28, 0x76b900, 0x1e293b);
    gridHelper.position.y = 0.002;
    this.arenaGroup.add(gridHelper);

    // Arena Perimeter Walls (Low tech barriers)
    const wallMat = new THREE.MeshStandardMaterial({
      color: 0x1e293b,
      roughness: 0.5,
      metalness: 0.4,
    });
    const arenaRadius = 14.2;
    const wallSpecs: Array<[number, number, number, number]> = [
      [0, arenaRadius, 28.4, 0.35],
      [0, -arenaRadius, 28.4, 0.35],
      [arenaRadius, 0, 0.35, 28.4],
      [-arenaRadius, 0, 0.35, 28.4],
    ];
    for (const [wx, wz, ww, wd] of wallSpecs) {
      const wMesh = new THREE.Mesh(new THREE.BoxGeometry(ww, 0.9, wd), wallMat);
      wMesh.position.set(wx, 0.45, wz);
      wMesh.visible = false; // Shown in Simulator mode
      wMesh.name = 'arena_wall';
      this.arenaGroup.add(wMesh);
      this.obstacleMeshes.push(wMesh);
      this.scanBounds.set(wMesh, new THREE.Box3().setFromObject(wMesh));
    }

    // Default ROS Test Obstacles
    const initialObstacles: Omit<ObstacleBox, 'id'>[] = [
      { x: 4.2, z: 4.5, width: 1.4, depth: 1.4, height: 1.5, color: 0x0066cc },
      { x: -4.5, z: 3.8, width: 1.8, depth: 1.2, height: 1.3, color: 0x76b900 },
      { x: 0.0, z: 6.8, width: 3.2, depth: 0.8, height: 1.4, color: 0x334155 },
      { x: -5.2, z: -4.2, width: 1.5, depth: 1.5, height: 1.6, color: 0x0284c7 },
      { x: 5.0, z: -3.8, width: 1.4, depth: 2.2, height: 1.4, color: 0x475569 },
      { x: 0.0, z: -6.5, width: 2.8, depth: 0.9, height: 1.3, color: 0x76b900 },
    ];
    for (const o of initialObstacles) {
      this.spawnObstacle(o.x, o.z, o.width, o.depth, o.height, o.color);
    }

    // 360-Degree RPLIDAR Laser Ray Lines + Hit Point Cloud
    const linePositions = new Float32Array(this.lidarRaysCount * 2 * 3);
    const lineColors = new Float32Array(this.lidarRaysCount * 2 * 4);
    const lineGeo = new THREE.BufferGeometry();
    lineGeo.setAttribute('position', new THREE.BufferAttribute(linePositions, 3).setUsage(THREE.DynamicDrawUsage));
    lineGeo.setAttribute('color', new THREE.BufferAttribute(lineColors, 4).setUsage(THREE.DynamicDrawUsage));
    this.lidarLinesMesh = new THREE.LineSegments(
      lineGeo,
      new THREE.LineBasicMaterial({
        vertexColors: true,
        transparent: true,
        depthWrite: false,
        toneMapped: false,
        blending: THREE.AdditiveBlending,
      })
    );
    this.lidarLinesMesh.visible = false;
    this.lidarLinesMesh.frustumCulled = false;
    this.scene.add(this.lidarLinesMesh);

    const ptPositions = new Float32Array(this.lidarRaysCount * 3);
    const ptColors = new Float32Array(this.lidarRaysCount * 3);
    const ptGeo = new THREE.BufferGeometry();
    ptGeo.setAttribute('position', new THREE.BufferAttribute(ptPositions, 3).setUsage(THREE.DynamicDrawUsage));
    ptGeo.setAttribute('color', new THREE.BufferAttribute(ptColors, 3).setUsage(THREE.DynamicDrawUsage));
    this.lidarPointsMesh = new THREE.Points(
      ptGeo,
      new THREE.PointsMaterial({
        size: 0.075,
        toneMapped: false,
        vertexColors: true,
        sizeAttenuation: true,
      })
    );
    this.lidarPointsMesh.visible = false;
    this.lidarPointsMesh.frustumCulled = false;
    this.scene.add(this.lidarPointsMesh);

    this.setArenaObstaclesVisible(false);
  }

  private initAprilTagMazeAndCodeDrawer(): void {
    const maxAniso = this.renderer.capabilities.getMaxAnisotropy();
    this.mazeScene = buildAprilTagMazeScene(maxAniso, !isSoftwareGl);
    this.scene.add(this.mazeScene.root);

    this.codeExecutor.trail.root.visible = false;
    this.scene.add(this.codeExecutor.trail.root);

    const domEl = this.renderer.domElement;

    const updatePointerNdc = (e: PointerEvent) => {
      const rect = domEl.getBoundingClientRect();
      this.dragPointerNdc.x = ((e.clientX - rect.left) / rect.width) * 2 - 1;
      this.dragPointerNdc.y = -((e.clientY - rect.top) / rect.height) * 2 + 1;
    };

    domEl.addEventListener('pointerdown', (e) => {
      if (this.mode !== 'apriltag' || e.button !== 0) return;
      updatePointerNdc(e);
      this.dragRaycaster.setFromCamera(this.dragPointerNdc, this.camera);
      const hits = this.dragRaycaster.intersectObjects(
        this.mazeScene.getDraggables(),
        false
      );
      if (hits.length === 0) return;

      const hitObj = hits[0].object;
      const dragType = hitObj.userData.dragType;
      if (dragType === 'apriltag') {
        const tagId = Number(hitObj.userData.tagId);
        const board = this.mazeScene.tagBoards.find((b) => b.tagId === tagId);
        if (board) {
          this.activeDragTarget = { kind: 'apriltag', board };
          this.selectedTagBoard = board;
          this.controls.enabled = false;
          domEl.style.cursor = 'grabbing';
        }
      } else if (dragType === 'obstacle') {
        const obsId = String(hitObj.userData.obstacleId);
        const obstacle = this.mazeScene.obstacles.find((o) => o.id === obsId);
        if (obstacle) {
          this.activeDragTarget = { kind: 'obstacle', obstacle };
          this.controls.enabled = false;
          domEl.style.cursor = 'grabbing';
        }
      }
    });

    domEl.addEventListener('pointermove', (e) => {
      if (this.mode !== 'apriltag') return;
      updatePointerNdc(e);
      if (!this.activeDragTarget) return;

      this.dragRaycaster.setFromCamera(this.dragPointerNdc, this.camera);
      if (!this.dragRaycaster.ray.intersectPlane(this.dragPlane, this.dragIntersect)) {
        return;
      }

      const limit = ROOM_HALF_M - 0.16;
      const cx = Math.max(-limit, Math.min(limit, this.dragIntersect.x));
      const cz = Math.max(-limit, Math.min(limit, this.dragIntersect.z));

      if (this.activeDragTarget.kind === 'apriltag') {
        this.activeDragTarget.board.group.position.set(cx, 0, cz);
      } else {
        const obs = this.activeDragTarget.obstacle;
        obs.mesh.position.set(cx, obs.height / 2, cz);
        obs.x = cx;
        obs.z = cz;
      }
    });

    const endDrag = () => {
      if (!this.activeDragTarget) return;
      this.activeDragTarget = null;
      this.controls.enabled = true;
      domEl.style.cursor = '';
    };
    domEl.addEventListener('pointerup', endDrag);
    domEl.addEventListener('pointercancel', endDrag);
    window.addEventListener('pointerup', endDrag);
  }

  private spawnObstacle(
    x: number,
    z: number,
    width = 1.4,
    depth = 1.4,
    height = 1.4,
    color = 0x76b900
  ): void {
    const id = `obs_${Date.now()}_${Math.random().toString(36).slice(2, 6)}`;
    const obs: ObstacleBox = { id, x, z, width, depth, height, color };
    this.obstacles.push(obs);

    const mesh = new THREE.Mesh(
      new THREE.BoxGeometry(width, height, depth),
      new THREE.MeshStandardMaterial({
        color,
        roughness: 0.35,
        metalness: 0.45,
      })
    );
    mesh.position.set(x, height / 2, z);
    mesh.castShadow = !isSoftwareGl;
    mesh.receiveShadow = true;
    mesh.visible = this.mode === 'simulator';
    mesh.userData.obstacleId = id;
    this.arenaGroup.add(mesh);
    this.obstacleMeshes.push(mesh);
    this.scanBounds.set(mesh, new THREE.Box3().setFromObject(mesh));
    this.updateSimStatusBar();
  }

  private clearCustomObstacles(): void {
    this.obstacles = [];
    for (let i = this.obstacleMeshes.length - 1; i >= 0; i--) {
      const m = this.obstacleMeshes[i];
      if (m.name !== 'arena_wall') {
        this.scanBounds.delete(m);
        this.arenaGroup.remove(m);
        m.geometry.dispose();
        this.obstacleMeshes.splice(i, 1);
      }
    }
    this.updateSimStatusBar();
  }

  private setArenaObstaclesVisible(visible: boolean): void {
    for (const m of this.obstacleMeshes) {
      m.visible = visible;
    }
    this.lidarLinesMesh.visible = visible && this.lidarScanEnabled && this.powerOn;
    this.lidarPointsMesh.visible = visible && this.lidarScanEnabled && this.powerOn;
  }

  private initUI(): void {
    // 1. Mode Switching Tabs
    const modeBtns = document.querySelectorAll<HTMLButtonElement>('[data-mode-btn]');
    modeBtns.forEach((btn) => {
      btn.addEventListener('click', () => {
        const nextMode = btn.getAttribute('data-mode-btn') as AppMode;
        if (nextMode) this.switchMode(nextMode);
      });
    });

    // 2. Build 8 Hotspot Pins (3D Overlay) & 8 Dock Buttons
    const hotspotsLayer = document.getElementById('hotspots-layer')!;
    const dockContainer = document.getElementById('hotspot-buttons-container')!;

    for (const hs of JETBOT_HOTSPOTS) {
      // Projected 3D pin
      const pin = document.createElement('button');
      pin.type = 'button';
      pin.className = 'hotspot-pin';
      pin.setAttribute('aria-label', `Hotspot ${hs.id}: ${hs.name}`);
      pin.innerHTML = `<span class="pin-num">${hs.id}</span><span>${hs.name}</span>`;
      pin.addEventListener('click', () => this.selectHotspot(hs.id, true));
      hotspotsLayer.appendChild(pin);
      this.hotspotPinEls.set(hs.id, pin);

      // Dock button
      const dBtn = document.createElement('button');
      dBtn.type = 'button';
      dBtn.className = 'hotspot-dock-btn';
      dBtn.setAttribute('data-hotspot-dock', String(hs.id));
      dBtn.innerHTML = `<span class="num-badge">${hs.id}</span><span class="truncate">${hs.name}</span>`;
      dBtn.addEventListener('click', () => this.selectHotspot(hs.id, true));
      dockContainer.appendChild(dBtn);
    }

    // Close contextual info card
    document.getElementById('btn-close-info')?.addEventListener('click', () => {
      document.getElementById('context-info-card')?.classList.add('hidden');
    });

    // Showroom Toggles
    const autoRotBtn = document.getElementById('btn-auto-rotate')!;
    autoRotBtn.addEventListener('click', () => {
      this.autoRotate = !this.autoRotate;
      this.controls.autoRotate = this.autoRotate && !isSoftwareGl;
      this.controls.autoRotateSpeed = 2.0;
      autoRotBtn.setAttribute('aria-pressed', String(this.autoRotate));
      autoRotBtn.textContent = `Tự động xoay: ${this.autoRotate ? 'BẬT' : 'TẮT'}`;
      autoRotBtn.classList.toggle('primary', this.autoRotate);
    });

    const lidarTierBtn = document.getElementById('btn-toggle-lidar-tier')!;
    lidarTierBtn.addEventListener('click', () => {
      this.lidarTierVisible = !this.lidarTierVisible;
      this.jetbot.groups.rplidarAssy.visible = this.lidarTierVisible;
      lidarTierBtn.setAttribute('aria-pressed', String(this.lidarTierVisible));
      lidarTierBtn.textContent = `Tầng RPLIDAR: ${this.lidarTierVisible ? 'HIỆN' : 'ẨN (Lộ Jetson Nano)'}`;
      lidarTierBtn.classList.toggle('primary', !this.lidarTierVisible);
    });

    document.getElementById('btn-reset-camera')?.addEventListener('click', () => {
      this.flyCameraTo([-2.35, 1.85, 2.55], [0, 0.78, 0]);
    });

    // 3. Mode 2: Exploded View Slider & 7-Step Assembly Wizard
    const explodedSlider = document.getElementById('exploded-slider') as HTMLInputElement;
    const explodedLabel = document.getElementById('exploded-percent-label')!;
    explodedSlider.addEventListener('input', () => {
      const val = Number(explodedSlider.value);
      explodedLabel.textContent = `${val}%`;
      this.targetExplodedFactor = val / 100;
    });

    document.querySelectorAll<HTMLButtonElement>('[data-explode-preset]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const pct = Number(btn.getAttribute('data-explode-preset'));
        explodedSlider.value = String(pct);
        explodedLabel.textContent = `${pct}%`;
        this.targetExplodedFactor = pct / 100;
      });
    });

    const stepDotsContainer = document.getElementById('step-dots-container')!;
    for (let s = 1; s <= 7; s++) {
      const sBtn = document.createElement('button');
      sBtn.type = 'button';
      sBtn.className = 'step-pill-btn';
      sBtn.setAttribute('data-step-btn', String(s));
      sBtn.textContent = `B${s}`;
      sBtn.setAttribute('aria-label', `Bước lắp đặt ${s}`);
      sBtn.addEventListener('click', () => this.setAssemblyStep(s));
      stepDotsContainer.appendChild(sBtn);
    }

    document.getElementById('btn-step-prev')?.addEventListener('click', () => {
      this.setAssemblyStep(Math.max(1, this.activeAssemblyStep - 1));
    });
    document.getElementById('btn-step-next')?.addEventListener('click', () => {
      this.setAssemblyStep(Math.min(7, this.activeAssemblyStep + 1));
    });

    // 4. Mode 3: Driving, Gamepad & Lidar Simulator Controls
    this.initDrivingControls();

    // 5. Mode 4: Telemetry & Interactive Hardware Wiring Diagram
    this.initWiringDiagram();

    // 6. Collapsible Bottom Dock (`H` shortcut or button click)
    const dockWrapper = document.getElementById('bottom-dock-wrapper')!;
    const dockToggleBtn = document.getElementById('btn-toggle-dock')!;
    const dockToggleLabel = document.getElementById('dock-toggle-label')!;
    const toggleDock = () => {
      const collapsed = dockWrapper.classList.toggle('collapsed');
      dockToggleLabel.textContent = collapsed
        ? '▴ Mở rộng bảng điều khiển [H]'
        : '▾ Thu gọn bảng điều khiển [H]';
    };
    dockToggleBtn.addEventListener('click', toggleDock);

    // 7. GLB/GLTF File Loader
    this.initGlbLoader();

    // 8. Real Hardware Photo Gallery Modal
    this.initPhotoGallery();

    // 9. Mode 05 Controls, Shared Code Drawer & Full HUD Toggle
    this.initAprilTagAndCodeUI();
  }

  private toggleFullHud(force?: boolean): void {
    this.fullHudHidden = force !== undefined ? force : !this.fullHudHidden;
    document.body.classList.toggle('hud-hidden', this.fullHudHidden);
    document
      .getElementById('btn-show-hud-corner')
      ?.classList.toggle('hidden', !this.fullHudHidden);
  }

  private initAprilTagAndCodeUI(): void {
    // Full HUD Hide/Show buttons
    document
      .getElementById('btn-toggle-full-hud')
      ?.addEventListener('click', () => this.toggleFullHud(true));
    document
      .getElementById('btn-maze-hide-hud')
      ?.addEventListener('click', () => this.toggleFullHud(true));
    document
      .getElementById('btn-show-hud-corner')
      ?.addEventListener('click', () => this.toggleFullHud(false));

    // Mode 05 Maze Run Controls
    document.getElementById('btn-maze-run-1')?.addEventListener('click', () => {
      this.startMazeRuns(1);
    });
    document.getElementById('btn-maze-run-3')?.addEventListener('click', () => {
      this.startMazeRuns(3);
    });
    document.getElementById('btn-maze-stop')?.addEventListener('click', () => {
      this.mazeNavigator.stop();
      this.codeExecutor.stop('Đã dừng');
      this.updateAprilTagHudDom();
    });
    document.getElementById('btn-maze-add-obs')?.addEventListener('click', () => {
      // Spawn a realistic crate 0.55 m ahead of the robot (or inside room) for instant obstacle testing
      const dist = 0.55;
      const ox = Math.max(
        -ROOM_HALF_M + 0.25,
        Math.min(ROOM_HALF_M - 0.25, this.pose.x + Math.sin(this.pose.heading) * dist)
      );
      const oz = Math.max(
        -ROOM_HALF_M + 0.25,
        Math.min(ROOM_HALF_M - 0.25, this.pose.z + Math.cos(this.pose.heading) * dist)
      );
      const kind = this.mazeScene.obstacles.length % 2 === 0 ? 'box' : 'cylinder';
      this.mazeScene.addPhysicalObstacle(ox, oz, kind);
    });
    document.getElementById('btn-maze-reset')?.addEventListener('click', () => {
      this.mazeNavigator.stop();
      this.codeExecutor.stop('Đã đặt lại phòng');
      this.codeExecutor.clearTrail();
      this.mazeScene.resetLayout();
      this.resetPoseToMazeStart();
      this.updateAprilTagHudDom();
    });

    // Shared Code-to-Trajectory Drawer (Modes 03 & 05)
    const codePanel = document.getElementById('code-drawer-panel')!;
    const codeInput = document.getElementById('bot-code-input') as HTMLTextAreaElement;
    const codeError = document.getElementById('bot-code-error')!;
    const codeStatus = document.getElementById('bot-code-status')!;
    const collapseBtn = document.getElementById('btn-code-collapse')!;

    collapseBtn.addEventListener('click', () => {
      const collapsed = codePanel.classList.toggle('collapsed');
      collapseBtn.textContent = collapsed ? '+' : '−';
    });

    const clearCodeError = () => {
      codeError.hidden = true;
      codeError.textContent = '';
      codeInput.removeAttribute('aria-invalid');
    };
    codeInput.addEventListener('input', clearCodeError);

    for (const [id, source, label] of [
      ['square', CODE_PRESET_SQUARE, 'Hình vuông'],
      ['triangle', CODE_PRESET_TRIANGLE, 'Hình tam giác'],
      ['star', CODE_PRESET_STAR, 'Ngôi sao'],
    ]) {
      document.getElementById(`btn-code-preset-${id}`)?.addEventListener('click', () => {
        codeInput.value = source;
        clearCodeError();
        codeStatus.classList.remove('error');
        codeStatus.textContent = `Đã nạp mẫu ${label}`;
      });
    }

    document.getElementById('btn-code-run')?.addEventListener('click', () => {
      this.runBotCodeFromText(codeInput.value);
    });

    document.getElementById('btn-code-stop')?.addEventListener('click', () => {
      this.codeExecutor.stop('Đã dừng bởi người dùng');
      codeStatus.classList.remove('error');
      codeStatus.textContent = 'Đã dừng';
    });

    document.getElementById('btn-code-clear')?.addEventListener('click', () => {
      this.codeExecutor.clearTrail();
      codeStatus.classList.remove('error');
      codeStatus.textContent = 'Đã xóa nét vẽ trên sàn';
    });
  }

  private resetPoseToMazeStart(): void {
    this.heldKeys.clear();
    this.virtualDrive.throttle = 0;
    this.virtualDrive.steering = 0;
    this.pose = {
      x: MAZE_START_POSE.x,
      z: MAZE_START_POSE.z,
      heading: MAZE_START_POSE.heading,
      leftWheelAngle: 0,
      rightWheelAngle: 0,
      casterSwivelAngle: 0,
      casterRollAngle: 0,
      leftRpm: 0,
      rightRpm: 0,
      linearVelocity: 0,
      angularVelocity: 0,
    };
    this.updateRobotTransform();
  }

  private startMazeRuns(totalRuns: 1 | 3): void {
    this.codeExecutor.stop();
    this.resetPoseToMazeStart();
    this.mazeNavigator.startRun(totalRuns);
    this.updateAprilTagHudDom();
  }

  private runBotCodeFromText(source: string): { ok: boolean; error?: string } {
    const codeStatus = document.getElementById('bot-code-status');
    const codeError = document.getElementById('bot-code-error');
    const codeInput = document.getElementById('bot-code-input');
    const parsed = parseBotCode(source);
    if (!parsed.ok) {
      if (codeError) {
        codeError.hidden = false;
        codeError.textContent = parsed.error ?? 'Lỗi cú pháp';
      }
      codeInput?.setAttribute('aria-invalid', 'true');
      return { ok: false, error: parsed.error };
    }
    if (codeError) {
      codeError.hidden = true;
      codeError.textContent = '';
    }
    codeInput?.removeAttribute('aria-invalid');

    const activeMode: 'simulator' | 'apriltag' =
      this.mode === 'apriltag' ? 'apriltag' : 'simulator';

    if (activeMode === 'apriltag') {
      this.mazeNavigator.stop();
    } else {
      this.autopilotEnabled = false;
      this.syncAutopilotBtn();
    }

    this.codeExecutor.start(parsed.commands, this.pose, activeMode);
    if (codeStatus) {
      codeStatus.classList.remove('error');
      codeStatus.textContent = `Đang chạy ${parsed.commands.length} bước...`;
    }
    return { ok: true };
  }

  private initDrivingControls(): void {
    // Keyboard WASD + Arrow keys + H (HUD) + Q/E (rotate selected AprilTag)
    window.addEventListener('keydown', (e) => {
      const target = e.target as HTMLElement | null;
      if (
        target &&
        (target.tagName === 'TEXTAREA' ||
          target.tagName === 'INPUT' ||
          target.isContentEditable)
      ) {
        return;
      }
      if (e.key === 'h' || e.key === 'H') {
        this.toggleFullHud();
        return;
      }
      if (this.mode === 'apriltag' && this.selectedTagBoard) {
        if (e.key === 'q' || e.key === 'Q') {
          this.selectedTagBoard.group.rotation.y += Math.PI / 12;
          return;
        }
        if (e.key === 'e' || e.key === 'E') {
          this.selectedTagBoard.group.rotation.y -= Math.PI / 12;
          return;
        }
      }
      this.heldKeys.add(e.key.toLowerCase());
    });
    window.addEventListener('keyup', (e) => {
      this.heldKeys.delete(e.key.toLowerCase());
    });
    window.addEventListener('blur', () => {
      this.heldKeys.clear();
      this.virtualDrive.throttle = 0;
      this.virtualDrive.steering = 0;
    });

    // Virtual Gamepad D-Pad hold buttons
    document.querySelectorAll<HTMLButtonElement>('[data-drive-dir]').forEach((btn) => {
      const dir = btn.getAttribute('data-drive-dir');
      const startHold = () => {
        btn.classList.add('active');
        this.autopilotEnabled = false;
        this.syncAutopilotBtn();
        if (dir === 'forward') this.virtualDrive.throttle = 1;
        if (dir === 'backward') this.virtualDrive.throttle = -1;
        if (dir === 'left') this.virtualDrive.steering = -1;
        if (dir === 'right') this.virtualDrive.steering = 1;
      };
      const endHold = () => {
        btn.classList.remove('active');
        if (dir === 'forward' || dir === 'backward') this.virtualDrive.throttle = 0;
        if (dir === 'left' || dir === 'right') this.virtualDrive.steering = 0;
      };
      btn.addEventListener('pointerdown', startHold);
      btn.addEventListener('pointerup', endHold);
      btn.addEventListener('pointerleave', endHold);
    });

    // Draggable Left & Right Analog Sticks on Waveshare Gamepad
    this.setupDraggableStick('stick-left-well', 'stick-left-cap', (dx, dy) => {
      this.virtualDrive.throttle = -dy;
      if (Math.abs(dx) > 0.2) this.virtualDrive.steering = dx;
    });
    this.setupDraggableStick('stick-right-well', 'stick-right-cap', (dx) => {
      this.virtualDrive.steering = dx;
    });

    // ABXY & Shoulder Buttons
    document.querySelectorAll<HTMLButtonElement>('[data-gp-action]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const act = btn.getAttribute('data-gp-action');
        if (act === 'a') {
          this.toggleAutopilot();
        } else if (act === 'b') {
          this.autopilotEnabled = false;
          this.syncAutopilotBtn();
          this.virtualDrive.throttle = 0;
          this.virtualDrive.steering = 0;
        } else if (act === 'x') {
          document.getElementById('btn-toggle-lidar-scan')?.click();
        } else if (act === 'y') {
          document.getElementById('btn-add-obstacle')?.click();
        }
      });
    });

    document.querySelectorAll<HTMLButtonElement>('[data-gp-btn]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const code = btn.getAttribute('data-gp-btn');
        if (code === 'R2') {
          this.virtualDrive.speedMultiplier =
            this.virtualDrive.speedMultiplier === 1.6 ? 1.0 : 1.6;
          btn.classList.toggle('active', this.virtualDrive.speedMultiplier > 1);
        } else if (code === 'L2') {
          this.virtualDrive.speedMultiplier =
            this.virtualDrive.speedMultiplier === 0.55 ? 1.0 : 0.55;
          btn.classList.toggle('active', this.virtualDrive.speedMultiplier < 1);
        } else if (code === 'R1') {
          document.getElementById('btn-toggle-lidar-scan')?.click();
        }
      });
    });

    document.querySelectorAll<HTMLButtonElement>('[data-gp-sys]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const sys = btn.getAttribute('data-gp-sys');
        if (sys === 'home') {
          document.getElementById('btn-reset-pose')?.click();
        } else if (sys === 'start') {
          this.toggleAutopilot();
        } else if (sys === 'select') {
          this.flyCameraTo([0, 8.5, -6.5], [this.pose.x, 0.5, this.pose.z]);
        }
      });
    });

    // Simulator Dock Buttons
    const lidarScanBtn = document.getElementById('btn-toggle-lidar-scan')!;
    lidarScanBtn.addEventListener('click', () => {
      this.lidarScanEnabled = !this.lidarScanEnabled;
      lidarScanBtn.setAttribute('aria-pressed', String(this.lidarScanEnabled));
      lidarScanBtn.textContent = `Tia Laser RPLIDAR 360°: ${this.lidarScanEnabled ? 'BẬT' : 'TẮT'}`;
      lidarScanBtn.classList.toggle('primary', this.lidarScanEnabled);
      this.lidarLinesMesh.visible = this.mode === 'simulator' && this.lidarScanEnabled && this.powerOn;
      this.lidarPointsMesh.visible = this.mode === 'simulator' && this.lidarScanEnabled && this.powerOn;
    });

    document.getElementById('btn-toggle-autopilot')?.addEventListener('click', () => {
      this.toggleAutopilot();
    });

    document.getElementById('btn-add-obstacle')?.addEventListener('click', () => {
      const angle = Math.random() * Math.PI * 2;
      const dist = 3.2 + Math.random() * 6.5;
      const x = Math.cos(angle) * dist;
      const z = Math.sin(angle) * dist;
      // Keep spawn away from current robot pose
      if (Math.hypot(x - this.pose.x, z - this.pose.z) < 2.2) return;
      const palette = [0x76b900, 0x0066cc, 0x0284c7, 0x475569];
      const color = palette[Math.floor(Math.random() * palette.length)];
      this.spawnObstacle(
        Number(x.toFixed(2)),
        Number(z.toFixed(2)),
        1.1 + Math.random() * 0.8,
        1.1 + Math.random() * 0.8,
        1.2 + Math.random() * 0.6,
        color
      );
    });

    document.getElementById('btn-clear-obstacles')?.addEventListener('click', () => {
      this.clearCustomObstacles();
    });

    document.getElementById('btn-reset-pose')?.addEventListener('click', () => {
      this.pose.x = 0;
      this.pose.z = 0;
      this.pose.heading = 0;
      this.pose.leftRpm = 0;
      this.pose.rightRpm = 0;
      this.pose.linearVelocity = 0;
      this.pose.angularVelocity = 0;
      this.updateRobotTransform();
      this.flyCameraTo([0, 4.5, -5.2], [0, 0.6, 0]);
    });
  }

  private setupDraggableStick(
    wellId: string,
    capId: string,
    onMove: (dx: number, dy: number) => void
  ): void {
    const well = document.getElementById(wellId);
    const cap = document.getElementById(capId);
    if (!well || !cap) return;

    let dragging = false;
    const maxRadius = 14;

    const updateStick = (clientX: number, clientY: number) => {
      const rect = well.getBoundingClientRect();
      const cx = rect.left + rect.width / 2;
      const cy = rect.top + rect.height / 2;
      let dx = clientX - cx;
      let dy = clientY - cy;
      const dist = Math.hypot(dx, dy);
      if (dist > maxRadius) {
        dx = (dx / dist) * maxRadius;
        dy = (dy / dist) * maxRadius;
      }
      cap.style.transform = `translate(${dx}px, ${dy}px)`;
      onMove(dx / maxRadius, dy / maxRadius);
    };

    well.addEventListener('pointerdown', (e) => {
      dragging = true;
      well.setPointerCapture(e.pointerId);
      updateStick(e.clientX, e.clientY);
    });
    well.addEventListener('pointermove', (e) => {
      if (!dragging) return;
      updateStick(e.clientX, e.clientY);
    });
    const resetStick = () => {
      dragging = false;
      cap.style.transform = 'translate(0px, 0px)';
      onMove(0, 0);
    };
    well.addEventListener('pointerup', resetStick);
    well.addEventListener('pointercancel', resetStick);
  }

  private toggleAutopilot(): void {
    this.autopilotEnabled = !this.autopilotEnabled;
    this.syncAutopilotBtn();
  }

  private syncAutopilotBtn(): void {
    const btn = document.getElementById('btn-toggle-autopilot');
    if (!btn) return;
    btn.setAttribute('aria-pressed', String(this.autopilotEnabled));
    btn.textContent = `Tự hành Tránh vật cản (ROS Nav): ${this.autopilotEnabled ? 'BẬT' : 'TẮT'}`;
    btn.classList.toggle('primary', this.autopilotEnabled);
  }

  private initWiringDiagram(): void {
    const nodesLayer = document.getElementById('wiring-nodes-layer')!;
    const svg = document.getElementById('wiring-svg')!;

    // Render SVG connections between nodes
    const nodeMap = new Map(WIRING_NODES.map((n) => [n.id, n]));
    let svgHtml = '';
    for (const edge of WIRING_EDGES) {
      const fromNode = nodeMap.get(edge.from);
      const toNode = nodeMap.get(edge.to);
      if (!fromNode || !toNode) continue;

      const x1 = fromNode.x * 10;
      const y1 = fromNode.y * 3.6;
      const x2 = toNode.x * 10;
      const y2 = toNode.y * 3.6;
      const stroke =
        edge.type === 'power'
          ? '#f59e0b'
          : edge.type === 'rf'
            ? '#38bdf8'
            : '#76b900';

      const mx = (x1 + x2) / 2;
      const my = (y1 + y2) / 2;

      svgHtml += `
        <line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" stroke="${stroke}" stroke-width="2.5" stroke-dasharray="${edge.type === 'rf' ? '6,4' : 'none'}" opacity="0.85" />
        <rect x="${mx - 72}" y="${my - 10}" width="144" height="20" rx="4" fill="#090d14" stroke="${stroke}" stroke-width="1" />
        <text x="${mx}" y="${my + 4}" fill="#e2e8f0" font-size="10" font-family="JetBrains Mono, monospace" text-anchor="middle">${edge.label}</text>
      `;
    }
    svg.innerHTML = svgHtml;

    // Render interactive node buttons
    for (const node of WIRING_NODES) {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = `wiring-node-btn ${node.id === this.selectedWiringNodeId ? 'active' : ''}`;
      btn.style.left = `${node.x}%`;
      btn.style.top = `${node.y}%`;
      btn.setAttribute('data-wiring-node', node.id);
      btn.innerHTML = `
        <span class="wn-title">${node.title}</span>
        <span class="wn-sub">${node.subtitle}</span>
        <span class="wn-volt">${node.voltage}</span>
      `;
      btn.addEventListener('click', () => {
        this.selectedWiringNodeId = node.id;
        document.querySelectorAll('.wiring-node-btn').forEach((el) => {
          el.classList.toggle(
            'active',
            el.getAttribute('data-wiring-node') === node.id
          );
        });
        document.getElementById('wiring-sel-bus')!.textContent = node.bus;
        document.getElementById('wiring-sel-title')!.textContent = `${node.title}:`;
        document.getElementById('wiring-sel-desc')!.textContent = node.details;
      });
      nodesLayer.appendChild(btn);
    }

    // Power ON/OFF toggle button on Telemetry card
    const pwrBtn = document.getElementById('btn-toggle-power')!;
    pwrBtn.addEventListener('click', () => {
      this.powerOn = !this.powerOn;
      document.body.setAttribute('data-power', this.powerOn ? 'on' : 'off');
      pwrBtn.textContent = `Công tắc: ${this.powerOn ? 'ON' : 'OFF'}`;
      // Animate physical 3D switch knob on rear of Waveshare PCB
      gsap.to(this.jetbot.animatable.powerSwitchKnob.position, {
        x: this.powerOn ? -0.4 : -0.35,
        duration: 0.25,
      });
      const telemetry = computeTelemetry(
        this.pose,
        this.lidarScanEnabled,
        this.powerOn,
        this.elapsedTotal
      );
      this.jetbot.updateOledScreen(telemetry);
      this.updateTelemetryDom(telemetry);
    });

    // Simulated 80% motor load button in Telemetry mode
    const loadBtn = document.getElementById('btn-tele-test-load')!;
    loadBtn.addEventListener('click', () => {
      this.simulatedLoadActive = !this.simulatedLoadActive;
      loadBtn.textContent = this.simulatedLoadActive
        ? 'Đang chạy Tải 80% (265 RPM) — Nhấn để Dừng'
        : 'Giả lập Tải Động cơ 80% (Test sụt áp & RPM)';
      if (this.simulatedLoadActive) {
        this.pose.leftRpm = 265;
        this.pose.rightRpm = 265;
        this.pose.linearVelocity = 0.27;
        this.pose.angularVelocity = 0.21;
      } else {
        this.pose.leftRpm = 0;
        this.pose.rightRpm = 0;
        this.pose.linearVelocity = 0;
        this.pose.angularVelocity = 0;
      }
      const telemetry = computeTelemetry(
        this.pose,
        this.lidarScanEnabled,
        this.powerOn,
        this.elapsedTotal
      );
      this.jetbot.updateOledScreen(telemetry);
      this.updateTelemetryDom(telemetry);
    });

    document.getElementById('btn-tele-View3d')?.addEventListener('click', () => {
      this.switchMode('showroom');
    });
  }

  private initGlbLoader(): void {
    const fileInput = document.getElementById('glb-file-input') as HTMLInputElement;
    const resetBtn = document.getElementById('btn-reset-model')!;
    const loader = new GLTFLoader();

    fileInput.addEventListener('change', () => {
      const file = fileInput.files?.[0];
      if (!file) return;
      const objectUrl = URL.createObjectURL(file);
      loader.load(
        objectUrl,
        (gltf) => {
          URL.revokeObjectURL(objectUrl);
          if (this.customGltfGroup) {
            this.scene.remove(this.customGltfGroup);
          }
          this.customGltfGroup = gltf.scene;
          // Auto-scale and ground the imported CAD model to match the 2.13 unit JetBot footprint
          const box = new THREE.Box3().setFromObject(this.customGltfGroup);
          const size = box.getSize(new THREE.Vector3());
          const maxDim = Math.max(size.x, size.y, size.z) || 1;
          const scale = 2.15 / maxDim;
          this.customGltfGroup.scale.setScalar(scale);

          const scaledBox = new THREE.Box3().setFromObject(this.customGltfGroup);
          const center = scaledBox.getCenter(new THREE.Vector3());
          this.customGltfGroup.position.set(
            -center.x,
            -scaledBox.min.y,
            -center.z
          );

          this.jetbot.root.visible = false;
          this.scene.add(this.customGltfGroup);
          resetBtn.classList.remove('hidden');
        },
        undefined,
        (err) => {
          console.error('Error loading GLB/GLTF file:', err);
          URL.revokeObjectURL(objectUrl);
        }
      );
    });

    resetBtn.addEventListener('click', () => {
      if (this.customGltfGroup) {
        this.scene.remove(this.customGltfGroup);
        this.customGltfGroup = undefined;
      }
      this.jetbot.root.visible = true;
      resetBtn.classList.add('hidden');
      fileInput.value = '';
    });
  }

  private initPhotoGallery(): void {
    const modal = document.getElementById('photo-gallery-modal') as HTMLDialogElement;
    const openBtn = document.getElementById('btn-photo-gallery')!;
    const closeBtn = document.getElementById('btn-close-gallery')!;
    const grid = document.getElementById('gallery-grid-container')!;

    grid.innerHTML = REAL_PHOTO_GALLERY.map(
      (item) => `
      <article class="gallery-item">
        <img src="${item.src}" alt="${item.title}" referrerpolicy="no-referrer" loading="lazy" />
        <div class="gallery-item-body">
          <h3 class="gallery-item-title">${item.title}</h3>
          <p class="gallery-item-desc">${item.caption}</p>
        </div>
      </article>
    `
    ).join('');

    openBtn.addEventListener('click', () => {
      if (typeof modal.showModal === 'function') modal.showModal();
      else modal.setAttribute('open', 'true');
    });
    closeBtn.addEventListener('click', () => {
      if (typeof modal.close === 'function') modal.close();
      else modal.removeAttribute('open');
    });
  }

  public switchMode(nextMode: AppMode): void {
    const prevMode = this.mode;
    this.mode = nextMode;
    document.body.setAttribute('data-mode', nextMode);

    // Stop active autonomous tasks when changing mode
    if (prevMode === 'apriltag' && nextMode !== 'apriltag') {
      this.mazeNavigator.stop();
      this.codeExecutor.stop();
      this.mazeScene.root.visible = false;
      this.arenaGroup.visible = true;
      this.jetbot.root.scale.setScalar(1);
      this.contactShadow.scale.setScalar(1);
      this.scene.background = new THREE.Color(0x090c10);
      this.scene.fog = new THREE.FogExp2(0x090c10, 0.032);
      this.controls.minDistance = 0.85;
      this.controls.maxDistance = 18;
      this.codeExecutor.clearTrail();
    } else if (prevMode === 'simulator' && nextMode !== 'simulator') {
      this.codeExecutor.stop();
      this.codeExecutor.clearTrail();
    }

    // Update top nav active state
    document.querySelectorAll<HTMLButtonElement>('[data-mode-btn]').forEach((btn) => {
      btn.classList.toggle('active', btn.getAttribute('data-mode-btn') === nextMode);
    });

    // Update bottom dock section visibility
    document.getElementById('dock-mode-showroom')?.classList.toggle('hidden', nextMode !== 'showroom');
    document.getElementById('dock-mode-assembly')?.classList.toggle('hidden', nextMode !== 'assembly');
    document.getElementById('dock-mode-simulator')?.classList.toggle('hidden', nextMode !== 'simulator');
    document.getElementById('dock-mode-telemetry')?.classList.toggle('hidden', nextMode !== 'telemetry');
    document.getElementById('dock-mode-apriltag')?.classList.toggle('hidden', nextMode !== 'apriltag');

    // Toggle auxiliary overlays
    document.getElementById('hotspots-layer')?.classList.toggle('hidden', nextMode !== 'showroom');
    document.getElementById('sensor-pip-cluster')?.classList.toggle('hidden', nextMode !== 'simulator');
    document.getElementById('gamepad-widget')?.classList.toggle('hidden', nextMode !== 'simulator');
    document.getElementById('telemetry-dashboard')?.classList.toggle('hidden', nextMode !== 'telemetry');
    document.getElementById('apriltag-hud-cluster')?.classList.toggle('hidden', nextMode !== 'apriltag');
    document
      .getElementById('code-drawer-panel')
      ?.classList.toggle('hidden', nextMode !== 'simulator' && nextMode !== 'apriltag');

    this.codeExecutor.trail.root.visible =
      nextMode === 'simulator' || nextMode === 'apriltag';

    const infoCard = document.getElementById('context-info-card')!;
    if (nextMode === 'showroom') {
      infoCard.classList.remove('hidden');
      this.targetExplodedFactor = 0;
      this.setAssemblyStep(7, false);
      this.pose.x = 0;
      this.pose.z = 0;
      this.pose.heading = 0;
      this.updateRobotTransform();
      this.setArenaObstaclesVisible(false);
      this.selectHotspot(this.activeHotspotId, true);
    } else if (nextMode === 'assembly') {
      infoCard.classList.remove('hidden');
      this.pose.x = 0;
      this.pose.z = 0;
      this.pose.heading = 0;
      this.updateRobotTransform();
      this.setArenaObstaclesVisible(false);
      this.setAssemblyStep(this.activeAssemblyStep, true);
    } else if (nextMode === 'simulator') {
      infoCard.classList.add('hidden');
      this.targetExplodedFactor = 0;
      this.setAssemblyStep(7, false);
      this.jetbot.groups.rplidarAssy.visible = true;
      this.pose.x = 0;
      this.pose.z = 0;
      this.pose.heading = 0;
      this.updateRobotTransform();
      this.setArenaObstaclesVisible(true);
      this.flyCameraTo([0, 4.5, -5.2], [this.pose.x, 0.6, this.pose.z]);
    } else if (nextMode === 'telemetry') {
      infoCard.classList.add('hidden');
      this.targetExplodedFactor = 0;
      this.setAssemblyStep(7, false);
      this.setArenaObstaclesVisible(false);
    } else if (nextMode === 'apriltag') {
      infoCard.classList.add('hidden');
      this.targetExplodedFactor = 0;
      this.setAssemblyStep(7, false);
      this.jetbot.groups.rplidarAssy.visible = true;
      this.setArenaObstaclesVisible(false);
      this.arenaGroup.visible = false;
      this.mazeScene.root.visible = true;
      this.jetbot.root.scale.setScalar(0.1);
      this.contactShadow.scale.setScalar(0.1);
      this.scene.background = new THREE.Color(0x101820);
      this.scene.fog = null;
      this.controls.minDistance = 0.45;
      this.controls.maxDistance = 10;
      this.resetPoseToMazeStart();
      this.flyCameraTo([0, 5.15, -4.65], [0, 0.12, 0.04]);
      this.updateAprilTagHudDom();
    }
  }

  private selectHotspot(id: number, animateCamera = true): void {
    const hs = JETBOT_HOTSPOTS.find((h) => h.id === id);
    if (!hs) return;
    this.activeHotspotId = id;

    // Highlight active pin & dock button
    this.hotspotPinEls.forEach((el, key) => {
      el.classList.toggle('active', key === id);
    });
    document.querySelectorAll<HTMLButtonElement>('[data-hotspot-dock]').forEach((btn) => {
      btn.classList.toggle('active', Number(btn.getAttribute('data-hotspot-dock')) === id);
    });

    // If user clicks Jetson Nano hotspot while Lidar tier hides it, ensure clear view
    this.populateInfoCardForHotspot(hs);
    document.getElementById('context-info-card')?.classList.remove('hidden');

    if (animateCamera) {
      this.flyCameraTo(hs.cameraPos, hs.cameraTarget);
    }
  }

  private populateInfoCardForHotspot(hs: HotspotSpec): void {
    document.getElementById('info-code')!.textContent = hs.code;
    document.getElementById('info-title')!.textContent = `${hs.id}. ${hs.name}`;
    document.getElementById('info-subtitle')!.textContent = `Vị trí: ${hs.locationLabel}`;
    const lbl1 = document.getElementById('info-meta-label-1');
    const lbl2 = document.getElementById('info-meta-label-2');
    if (lbl1) lbl1.textContent = 'ĐIỆN ÁP HOẠT ĐỘNG';
    if (lbl2) lbl2.textContent = 'GIAO THỨC KẾT NỐI';
    document.getElementById('info-voltage')!.textContent = hs.voltage;
    document.getElementById('info-protocol')!.textContent = hs.protocol;
    document.getElementById('info-desc')!.textContent = hs.summary;

    const img = document.getElementById('info-image') as HTMLImageElement;
    img.src = hs.image;
    img.alt = hs.name;

    const grid = document.getElementById('info-specs-grid')!;
    grid.innerHTML = hs.specs
      .map(
        (s) => `
      <div class="spec-row">
        <span class="spec-row-label">${s.label}</span>
        <span class="spec-row-val">${s.value}</span>
      </div>
    `
      )
      .join('');
  }

  private setAssemblyStep(stepNum: number, animateCamera = true): void {
    this.activeAssemblyStep = stepNum;
    const state = computeAssemblyStepState(stepNum);
    const g = this.jetbot.groups;

    g.chassis.visible = state.chassis;
    g.motors.visible = state.motors;
    g.frontCaster.visible = state.casters;
    g.rearCaster.visible = state.casters;
    g.smaConnectors.visible = state.smaConnectors;
    g.leftWheel.visible = state.wheels;
    g.rightWheel.visible = state.wheels;
    g.battery.visible = state.battery;
    g.wavesharePcb.visible = state.wavesharePcb;
    g.jetsonNano.visible = state.jetsonNano;
    g.cameraAssy.visible = state.cameraAssy;
    g.rplidarAssy.visible = state.rplidarAssy && this.lidarTierVisible;
    g.antennas.visible = state.antennas;

    // Update UI indicator & step buttons
    const indicator = document.getElementById('assembly-step-indicator');
    if (indicator) {
      indicator.textContent = `QUY TRÌNH LẮP RÁP: BƯỚC ${stepNum} / 7 ${stepNum === 7 ? '(HOÀN TẤT)' : ''}`;
    }

    document.querySelectorAll<HTMLButtonElement>('[data-step-btn]').forEach((btn) => {
      const s = Number(btn.getAttribute('data-step-btn'));
      btn.classList.toggle('active', s === stepNum);
      btn.classList.toggle('completed', s < stepNum);
    });

    const stepInfo = ASSEMBLY_STEPS.find((item) => item.step === stepNum);
    if (stepInfo && this.mode === 'assembly') {
      document.getElementById('info-code')!.textContent = `ASSEMBLY STEP 0${stepInfo.step}/07`;
      document.getElementById('info-title')!.textContent = stepInfo.title;
      document.getElementById('info-subtitle')!.textContent = stepInfo.subtitle;
      const lbl1 = document.getElementById('info-meta-label-1');
      const lbl2 = document.getElementById('info-meta-label-2');
      if (lbl1) lbl1.textContent = 'TRẠNG THÁI LẮP ĐẶT';
      if (lbl2) lbl2.textContent = 'VẬT TƯ & ỐC VÍT SỬ DỤNG';
      document.getElementById('info-voltage')!.textContent = `Bước ${stepInfo.step} / 7 · Chuẩn cơ khí M2.5/M3`;
      document.getElementById('info-protocol')!.textContent = stepInfo.fasteners;
      document.getElementById('info-desc')!.textContent = stepInfo.description;

      const img = document.getElementById('info-image') as HTMLImageElement;
      img.src = stepInfo.image;
      img.alt = stepInfo.title;

      const grid = document.getElementById('info-specs-grid')!;
      grid.innerHTML = stepInfo.checkPoints
        .map(
          (cp, idx) => `
        <div class="spec-row">
          <span class="spec-row-label">Kiểm tra #${idx + 1}</span>
          <span class="spec-row-val">${cp}</span>
        </div>
      `
        )
        .join('');

      if (animateCamera) {
        this.flyCameraTo(stepInfo.cameraPos, stepInfo.cameraTarget);
      }
    }
  }

  private flyCameraTo(
    pos: [number, number, number],
    target: [number, number, number]
  ): void {
    gsap.to(this.camera.position, {
      x: pos[0],
      y: pos[1],
      z: pos[2],
      duration: 0.75,
      ease: 'power2.out',
    });
    gsap.to(this.controls.target, {
      x: target[0],
      y: target[1],
      z: target[2],
      duration: 0.75,
      ease: 'power2.out',
    });
  }

  private readCombinedDriveInput(): DriveInput {
    let throttle = this.virtualDrive.throttle;
    let steering = this.virtualDrive.steering;

    // Keyboard WASD / Arrow Keys
    if (this.heldKeys.has('w') || this.heldKeys.has('arrowup')) throttle = 1;
    if (this.heldKeys.has('s') || this.heldKeys.has('arrowdown')) throttle = -1;
    if (this.heldKeys.has('a') || this.heldKeys.has('arrowleft')) steering = -1;
    if (this.heldKeys.has('d') || this.heldKeys.has('arrowright')) steering = 1;

    // Physical Web Gamepad API
    if (typeof navigator.getGamepads === 'function') {
      const pads = navigator.getGamepads();
      for (const gp of pads) {
        if (!gp || !gp.connected) continue;
        const ly = -(gp.axes[1] ?? 0);
        const rx = gp.axes[2] ?? gp.axes[0] ?? 0;
        if (Math.abs(ly) > 0.12) throttle = ly;
        if (Math.abs(rx) > 0.12) steering = rx;
        break;
      }
    }

    // ROS Autonomous Obstacle Avoidance Mode
    if (this.autopilotEnabled && this.mode === 'simulator') {
      // Check front sector rays (indices around 0 / 90)
      let minFrontDist = 12.0;
      let leftClearance = 0;
      let rightClearance = 0;
      for (let i = 0; i < this.lidarRaysCount; i++) {
        const angleRad = (i / this.lidarRaysCount) * Math.PI * 2;
        const d = this.lidarDistances[i];
        if (Math.cos(angleRad) > 0.7) {
          minFrontDist = Math.min(minFrontDist, d);
        }
        if (Math.sin(angleRad) > 0.2) leftClearance += d;
        if (Math.sin(angleRad) < -0.2) rightClearance += d;
      }
      if (minFrontDist < 2.4) {
        throttle = 0.2;
        steering = leftClearance > rightClearance ? -0.85 : 0.85;
      } else {
        throttle = 0.72;
        steering = Math.sin(this.elapsedTotal * 0.7) * 0.2;
      }
    }

    // Simulated 80% load in Telemetry Mode
    if (this.mode === 'telemetry' && this.simulatedLoadActive) {
      throttle = 0.8;
      steering = 0;
    }

    return {
      throttle,
      steering,
      speedMultiplier: this.virtualDrive.speedMultiplier,
    };
  }

  private updateRobotTransform(): void {
    this.jetbot.root.position.set(this.pose.x, 0, this.pose.z);
    this.jetbot.root.rotation.y = this.pose.heading;

    this.contactShadow.position.set(this.pose.x, 0.004, this.pose.z);

    const anim = this.jetbot.animatable;
    anim.leftWheelSpin.rotation.x = this.pose.leftWheelAngle;
    anim.rightWheelSpin.rotation.x = this.pose.rightWheelAngle;
    anim.frontCasterSwivel.rotation.y = this.pose.casterSwivelAngle;
    anim.rearCasterSwivel.rotation.y = this.pose.casterSwivelAngle;
    anim.frontCasterRoller.rotation.x = this.pose.casterRollAngle;
    anim.rearCasterRoller.rotation.x = this.pose.casterRollAngle;
  }

  private updateExplodedGroups(dt: number): void {
    this.explodedFactor = THREE.MathUtils.damp(
      this.explodedFactor,
      this.targetExplodedFactor,
      8,
      dt
    );
    const offsets = computeExplodedOffsets(this.explodedFactor);
    const g = this.jetbot.groups;

    g.chassis.position.set(...offsets.chassis);
    g.motors.position.set(...offsets.motors);
    g.leftWheel.position.set(...offsets.leftWheel);
    g.rightWheel.position.set(...offsets.rightWheel);
    g.frontCaster.position.set(...offsets.frontCaster);
    g.rearCaster.position.set(...offsets.rearCaster);
    g.battery.position.set(...offsets.battery);
    g.wavesharePcb.position.set(...offsets.wavesharePcb);
    g.antennas.position.set(...offsets.antennas);
    g.jetsonNano.position.set(...offsets.jetsonNano);
    g.cameraAssy.position.set(...offsets.cameraAssy);
    g.rplidarAssy.position.set(...offsets.rplidarAssy);
  }

  private performLidarScanAndDrawRadar(): void {
    this.jetbot.lidarOriginAnchor.getWorldPosition(_lidarOriginWorld);
    const maxRange = 12.0;
    const linePosAttr = this.lidarLinesMesh.geometry.getAttribute(
      'position'
    ) as THREE.BufferAttribute;
    const lineColAttr = this.lidarLinesMesh.geometry.getAttribute(
      'color'
    ) as THREE.BufferAttribute;
    const ptPosAttr = this.lidarPointsMesh.geometry.getAttribute(
      'position'
    ) as THREE.BufferAttribute;
    const ptColAttr = this.lidarPointsMesh.geometry.getAttribute(
      'color'
    ) as THREE.BufferAttribute;

    let minHitDist = maxRange;
    const sweep = this.jetbot.animatable.rplidarTurret.rotation.y;
    const fullTurn = Math.PI * 2;
    const bounds = [...this.scanBounds.values()];

    for (let i = 0; i < this.lidarRaysCount; i++) {
      const localAngle = (i / this.lidarRaysCount) * Math.PI * 2;
      const worldAngle = localAngle + this.pose.heading;
      _rayDir.set(Math.sin(worldAngle), 0, Math.cos(worldAngle));
      this.scanRay.set(_lidarOriginWorld, _rayDir);
      let hitDist = maxRange;
      // Arena obstacles are fixed axis-aligned boxes. Avoid per-ray triangle tests and sorting.
      for (const box of bounds) {
        if (this.scanRay.intersectBox(box, this.scanHit)) {
          hitDist = Math.min(hitDist, this.scanHit.distanceTo(_lidarOriginWorld));
        }
      }
      this.lidarDistances[i] = hitDist;
      if (hitDist < minHitDist) minHitDist = hitDist;

      const endX = _lidarOriginWorld.x + _rayDir.x * hitDist;
      const endY = _lidarOriginWorld.y;
      const endZ = _lidarOriginWorld.z + _rayDir.z * hitDist;

      const isHit = hitDist < maxRange - 0.05;
      // Red/Orange for close obstacles, NVIDIA Green for clear rays
      const r = isHit ? 1.0 : 0.46;
      const g = isHit ? 0.24 : 0.72;
      const b = isHit ? 0.32 : 0.0;

      linePosAttr.setXYZ(
        i * 2,
        _lidarOriginWorld.x,
        _lidarOriginWorld.y,
        _lidarOriginWorld.z
      );
      linePosAttr.setXYZ(i * 2 + 1, endX, endY, endZ);
      // Clockwise sweep with a soft leading edge and a longer fading tail.
      const age = THREE.MathUtils.euclideanModulo(localAngle - sweep + Math.PI, fullTurn) - Math.PI;
      const pulse = Math.exp(-Math.abs(age) / (age < 0 ? 0.09 : 0.52));
      lineColAttr.setXYZW(i * 2, r, g, b, 0.035 + pulse * 0.45);
      lineColAttr.setXYZW(i * 2 + 1, r, g, b, 0.07 + pulse * 0.88);

      ptPosAttr.setXYZ(i, endX, isHit ? endY : -100, endZ);
      ptColAttr.setXYZ(i, 0.55 + pulse * 0.45, 0.05 + pulse * 0.28, 0.08 + pulse * 0.12);
    }

    linePosAttr.needsUpdate = true;
    lineColAttr.needsUpdate = true;
    ptPosAttr.needsUpdate = true;
    ptColAttr.needsUpdate = true;

    if (this.elapsedTotal - this.lastRadarUpdate < 1 / 30) return;
    this.lastRadarUpdate = this.elapsedTotal;
    // Draw 2D SLAM Point Cloud Radar Canvas
    const radarCanvas = document.getElementById(
      'lidar-radar-canvas'
    ) as HTMLCanvasElement | null;
    if (!radarCanvas) return;
    const ctx = radarCanvas.getContext('2d');
    if (!ctx) return;

    const w = radarCanvas.width;
    const h = radarCanvas.height;
    const cx = w / 2;
    const cy = h / 2;
    const maxPixR = Math.min(cx, cy) - 8;

    ctx.fillStyle = '#05080f';
    ctx.fillRect(0, 0, w, h);

    // Polar range rings
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.18)';
    ctx.lineWidth = 1;
    for (const rFrac of [0.33, 0.66, 1.0]) {
      ctx.beginPath();
      ctx.arc(cx, cy, maxPixR * rFrac, 0, Math.PI * 2);
      ctx.stroke();
    }

    // Crosshairs
    ctx.beginPath();
    ctx.moveTo(cx - maxPixR, cy);
    ctx.lineTo(cx + maxPixR, cy);
    ctx.moveTo(cx, cy - maxPixR);
    ctx.lineTo(cx, cy + maxPixR);
    ctx.stroke();

    // Plot scanned points in robot-local polar coordinates
    for (let i = 0; i < this.lidarRaysCount; i++) {
      const localAngle = (i / this.lidarRaysCount) * Math.PI * 2;
      const dist = this.lidarDistances[i];
      const normR = Math.min(1, dist / maxRange) * maxPixR;
      const px = cx - Math.sin(localAngle) * normR;
      const py = cy - Math.cos(localAngle) * normR;

      ctx.strokeStyle =
        dist < maxRange - 0.1
          ? 'rgba(244, 63, 94, 0.28)'
          : 'rgba(118, 185, 0, 0.15)';
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(px, py);
      ctx.stroke();

      if (dist < maxRange - 0.1) {
        ctx.fillStyle = '#f43f5e';
        ctx.fillRect(px - 2, py - 2, 4, 4);
      }
    }

    ctx.strokeStyle = '#a3e635';
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx - Math.sin(sweep) * maxPixR, cy - Math.cos(sweep) * maxPixR);
    ctx.stroke();

    // Robot center marker
    ctx.fillStyle = '#76b900';
    ctx.beginPath();
    ctx.arc(cx, cy, 4, 0, Math.PI * 2);
    ctx.fill();

    const hudEl = document.getElementById('lidar-hud-text');
    if (hudEl) {
      hudEl.textContent = `Quét: ${this.lidarRaysCount} tia · Gần nhất: ${(minHitDist * 0.1).toFixed(2)}m`;
    }
  }

  private renderFpvCameraPiP(): void {
    const fpvCanvas = document.getElementById(
      'fpv-canvas'
    ) as HTMLCanvasElement | null;
    if (!fpvCanvas) return;

    if (!this.fpvRenderer) {
      this.fpvRenderer = new THREE.WebGLRenderer({
        canvas: fpvCanvas,
        antialias: false,
      });
      this.fpvRenderer.outputColorSpace = THREE.SRGBColorSpace;
      this.fpvRenderer.toneMapping = THREE.ACESFilmicToneMapping;
      this.fpvRenderer.setSize(240, 150, false);
    }

    this.jetbot.fpvCameraAnchor.getWorldPosition(_fpvWorldPos);
    this.jetbot.fpvCameraAnchor.getWorldQuaternion(_fpvWorldQuat);

    this.fpvCamera.position.copy(_fpvWorldPos);
    _fpvLookDir.set(0, -0.08, 1).applyQuaternion(_fpvWorldQuat).add(_fpvWorldPos);
    this.fpvCamera.lookAt(_fpvLookDir);

    // Hide laser lines during FPV render so camera shows clean physical world
    const prevLines = this.lidarLinesMesh.visible;
    this.lidarLinesMesh.visible = false;
    this.fpvRenderer.render(this.scene, this.fpvCamera);
    this.lidarLinesMesh.visible = prevLines;
  }

  private renderAprilTagFpvAndOverlay(): void {
    const fpvCanvas = document.getElementById(
      'apriltag-fpv-canvas'
    ) as HTMLCanvasElement | null;
    if (!fpvCanvas) return;

    if (!this.apriltagFpvRenderer) {
      this.apriltagFpvRenderer = new THREE.WebGLRenderer({
        canvas: fpvCanvas,
        antialias: false,
      });
      this.apriltagFpvRenderer.outputColorSpace = THREE.SRGBColorSpace;
      this.apriltagFpvRenderer.toneMapping = THREE.ACESFilmicToneMapping;
      this.apriltagFpvRenderer.setSize(224, 168, false);
    }

    this.jetbot.root.updateMatrixWorld(true);
    this.jetbot.fpvCameraAnchor.getWorldPosition(_fpvWorldPos);
    const lookX = _fpvWorldPos.x + Math.sin(this.pose.heading);
    const lookZ = _fpvWorldPos.z + Math.cos(this.pose.heading);
    this.apriltagFpvCamera.position.copy(_fpvWorldPos);
    this.apriltagFpvCamera.lookAt(lookX, _fpvWorldPos.y, lookZ);
    this.apriltagFpvRenderer.render(this.scene, this.apriltagFpvCamera);

    // Draw AprilTag green detection box + red center dot + ID / z_m overlay
    const overlay = document.getElementById(
      'apriltag-fpv-overlay'
    ) as HTMLCanvasElement | null;
    if (!overlay) return;
    const ctx = overlay.getContext('2d');
    if (!ctx) return;

    const w = overlay.width;
    const h = overlay.height;
    ctx.clearRect(0, 0, w, h);

    // Subtle center crosshair
    ctx.strokeStyle = 'rgba(226, 232, 240, 0.35)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(w / 2 - 8, h / 2);
    ctx.lineTo(w / 2 + 8, h / 2);
    ctx.moveTo(w / 2, h / 2 - 8);
    ctx.lineTo(w / 2, h / 2 + 8);
    ctx.stroke();

    const scaleX = w / CAMERA_INTRINSICS.width;
    const scaleY = h / CAMERA_INTRINSICS.height;

    for (const tag of this.mazeNavigator.lastCameraResult.visibleTags) {
      if (tag.corners.length === 4) {
        ctx.strokeStyle = '#4ade80';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(tag.corners[0][0] * scaleX, tag.corners[0][1] * scaleY);
        for (let i = 1; i < 4; i++) {
          ctx.lineTo(tag.corners[i][0] * scaleX, tag.corners[i][1] * scaleY);
        }
        ctx.closePath();
        ctx.stroke();
      }
      const cx = tag.centerX * scaleX;
      const cy = tag.centerY * scaleY;
      ctx.fillStyle = '#ef4444';
      ctx.beginPath();
      ctx.arc(cx, cy, 3, 0, Math.PI * 2);
      ctx.fill();

      ctx.fillStyle = 'rgba(9, 12, 16, 0.72)';
      ctx.fillRect(Math.max(2, cx - 34), Math.max(2, cy - 22), 78, 14);
      ctx.fillStyle = '#a3e635';
      ctx.font = 'bold 9.5px JetBrains Mono, monospace';
      ctx.fillText(
        `ID:${tag.tagId} z=${tag.zM.toFixed(2)}m`,
        Math.max(4, cx - 31),
        Math.max(12, cy - 12)
      );
    }
  }

  private updateAprilTagHudDom(): void {
    const st = this.mazeNavigator.getStatus();
    const cam = this.mazeNavigator.lastCameraResult;
    const lid = this.mazeNavigator.lastLidarResult;
    const ts = this.mazeNavigator.tagState;

    const targetEl = document.getElementById('at-target-label');
    if (targetEl) targetEl.textContent = `TAG ${st.targetTagId}`;

    const runEl = document.getElementById('at-run-label');
    if (runEl) runEl.textContent = `${st.currentRun}/${st.totalRuns}`;

    const phaseEl = document.getElementById('at-phase-label');
    if (phaseEl) {
      phaseEl.textContent = st.phase;
      phaseEl.classList.toggle('warn', st.phase === 'OBSTACLE_STOP');
    }

    const roadEl = document.getElementById('at-road-label');
    if (roadEl) {
      roadEl.textContent = cam.roadStatus;
      roadEl.classList.toggle('ok', cam.roadStatus === 'Đường trống');
      roadEl.classList.toggle('warn', cam.roadStatus === 'Vật cản');
    }

    const lidarEl = document.getElementById('at-lidar-label');
    if (lidarEl) {
      lidarEl.textContent = lid.obstacleStop
        ? `${lid.frontMinM.toFixed(2)} m (DỪNG)`
        : `${lid.frontMinM.toFixed(2)} m`;
      lidarEl.classList.toggle('warn', lid.obstacleStop);
    }

    const poseEl = document.getElementById('at-tag-pose-label');
    if (poseEl) {
      poseEl.textContent =
        ts.seen && ts.tag_id !== null
          ? `ID ${ts.tag_id} · x=${ts.x_m.toFixed(2)}m · z=${ts.z_m.toFixed(2)}m`
          : 'Chưa thấy tag';
    }

    const footEl = document.getElementById('at-status-line');
    if (footEl) footEl.textContent = st.statusMessage;

    const summaryEl = document.getElementById('maze-dock-summary');
    if (summaryEl) {
      const doneRuns = st.runHistory.filter((r) => r.success).length;
      summaryEl.textContent = `Lượt đạt: ${doneRuns}/${st.totalRuns} · Tag: ${st.completedTagsInRun}/4 · Va chạm: ${st.collisionsInRun} · Vạch đỏ: ${st.redLineCrossingsInRun}`;
    }
  }

  private syncCodeStatusDom(): void {
    const codeStatus = document.getElementById('bot-code-status');
    if (!codeStatus) return;
    const cs = this.codeExecutor.getStatus();
    if (cs.running) {
      codeStatus.classList.remove('error');
      codeStatus.textContent = `Đang chạy bước ${cs.currentStepIndex + 1}/${cs.totalSteps} · ${cs.penDown ? 'Hạ bút' : 'Nhấc bút'}`;
    } else if (cs.finished || cs.stoppedReason.startsWith('Dừng')) {
      codeStatus.classList.toggle('error', cs.stoppedReason.includes('an toàn'));
      codeStatus.textContent = cs.stoppedReason;
    }
  }

  private exposeDebugHook(): void {
    const w = window as unknown as Record<string, unknown>;
    w.__jetbotDebug = {
      getMode: () => this.mode,
      switchMode: (m: AppMode) => this.switchMode(m),
      getPose: () => ({ ...this.pose }),
      setPose: (x: number, z: number, heading: number) => {
        this.pose.x = x;
        this.pose.z = z;
        this.pose.heading = heading;
        this.updateRobotTransform();
        if (this.mode === 'apriltag') {
          this.jetbot.root.updateMatrixWorld(true);
          this.jetbot.fpvCameraAnchor.getWorldPosition(_fpvWorldPos);
          this.jetbot.lidarOriginAnchor.getWorldPosition(_lidarOriginWorld);
          this.mazeNavigator.updateSensors(
            this.pose,
            this.mazeScene,
            _fpvWorldPos,
            _lidarOriginWorld
          );
          this.updateAprilTagHudDom();
        }
      },
      getAprilTagTelemetry: () => ({
        tagState: {
          seen: this.mazeNavigator.tagState.seen,
          tag_id: this.mazeNavigator.tagState.tag_id,
          x_m: this.mazeNavigator.tagState.x_m,
          y_m: this.mazeNavigator.tagState.y_m,
          z_m: this.mazeNavigator.tagState.z_m,
        },
        camera: this.mazeNavigator.lastCameraResult,
        lidar: {
          frontMinM: this.mazeNavigator.lastLidarResult.frontMinM,
          obstacleStop: this.mazeNavigator.lastLidarResult.obstacleStop,
        },
        navigator: this.mazeNavigator.getStatus(),
      }),
      moveTag: (tagId: number, x: number, z: number, rotY?: number) => {
        const board = this.mazeScene.tagBoards.find((b) => b.tagId === tagId);
        if (!board) return false;
        board.group.position.set(x, 0, z);
        if (rotY !== undefined) board.group.rotation.y = rotY;
        board.group.updateWorldMatrix(true, true);
        return true;
      },
      addMazeObstacle: (x: number, z: number, kind: 'box' | 'cylinder' = 'box') =>
        this.mazeScene.addPhysicalObstacle(x, z, kind).id,
      resetMaze: () => {
        this.mazeNavigator.stop();
        this.codeExecutor.stop();
        this.codeExecutor.clearTrail();
        this.mazeScene.resetLayout();
        this.resetPoseToMazeStart();
      },
      startMaze: (runs: 1 | 3 = 1) => this.startMazeRuns(runs),
      runCode: (code: string) => {
        const input = document.getElementById('bot-code-input') as HTMLTextAreaElement | null;
        if (input) input.value = code;
        return this.runBotCodeFromText(code);
      },
      getCodeStatus: () => this.codeExecutor.getStatus(),
      getTrailStats: () => this.codeExecutor.trail.getStats(),
      toggleFullHud: (hide?: boolean) => this.toggleFullHud(hide),
      stepTicks: (count: number, dt = 0.04) => {
        for (let i = 0; i < count; i++) {
          this.stepActiveSimulation(dt);
        }
        if (this.mode === 'apriltag') {
          this.updateAprilTagHudDom();
          this.renderAprilTagFpvAndOverlay();
        }
        this.syncCodeStatusDom();
      },
    };
  }

  private stepActiveSimulation(dt: number): void {
    const driveInput = this.readCombinedDriveInput();

    if (this.mode === 'apriltag') {
      this.jetbot.root.updateMatrixWorld(true);
      this.jetbot.fpvCameraAnchor.getWorldPosition(_fpvWorldPos);
      this.jetbot.lidarOriginAnchor.getWorldPosition(_lidarOriginWorld);

      if (this.codeExecutor.running) {
        this.mazeNavigator.updateSensors(
          this.pose,
          this.mazeScene,
          _fpvWorldPos,
          _lidarOriginWorld
        );
        this.pose = this.codeExecutor.step({
          mode: 'apriltag',
          pose: this.pose,
          dt,
          maze: this.mazeScene,
          frontLidarDistM: this.mazeNavigator.lastLidarResult.frontMinM,
        });
        this.updateRobotTransform();
      } else if (this.mazeNavigator.running) {
        const res = this.mazeNavigator.step(
          this.pose,
          this.mazeScene,
          dt,
          _fpvWorldPos,
          _lidarOriginWorld
        );
        this.pose = res.pose;
        this.updateRobotTransform();
      } else {
        this.mazeNavigator.updateSensors(
          this.pose,
          this.mazeScene,
          _fpvWorldPos,
          _lidarOriginWorld
        );
        // Optional manual WASD driving in Mode 05 with LIDAR <= 0.50m forward stop & red-line clamp
        if (Math.abs(driveInput.throttle) > 0.01 || Math.abs(driveInput.steering) > 0.01) {
          let vMps = driveInput.throttle * 0.45;
          if (vMps > 0 && this.mazeNavigator.lastLidarResult.obstacleStop) {
            vMps = 0;
          }
          const omega = -driveInput.steering * 1.4;
          const res = stepMazePose(this.pose, vMps, omega, dt, this.mazeScene);
          this.pose = res.pose;
          this.updateRobotTransform();
        }
      }
      return;
    }

    if (
      this.mode === 'simulator' ||
      (this.mode === 'telemetry' && this.simulatedLoadActive)
    ) {
      const prevX = this.pose.x;
      const prevZ = this.pose.z;

      if (this.mode === 'simulator' && this.codeExecutor.running) {
        // Cancel code execution if user grabs manual keyboard/gamepad controls
        if (
          Math.abs(driveInput.throttle) > 0.05 ||
          Math.abs(driveInput.steering) > 0.05
        ) {
          this.codeExecutor.stop('Đã dừng (người dùng điều khiển tay)');
        } else {
          this.pose = this.codeExecutor.step({
            mode: 'simulator',
            pose: this.pose,
            dt,
            simulatorObstacles: this.obstacles,
            simulatorUnitsPerMeter: 3.5,
          });
        }
      } else {
        const result = stepDifferentialDrive(
          this.pose,
          driveInput,
          dt,
          this.mode === 'simulator' ? this.obstacles : []
        );
        this.pose = result.pose;
      }

      if (this.mode === 'telemetry') {
        // Keep robot stationary on pedestal during telemetry load test while spinning wheels
        this.pose.x = 0;
        this.pose.z = 0;
        this.pose.heading = 0;
      } else {
        // Follow robot smoothly with OrbitControls target in Simulator mode
        const dx = this.pose.x - prevX;
        const dz = this.pose.z - prevZ;
        this.controls.target.x += dx;
        this.controls.target.z += dz;
        this.camera.position.x += dx;
        this.camera.position.z += dz;
      }
      this.updateRobotTransform();
    }
  }

  private updateHotspotScreenProjections(): void {
    if (this.mode !== 'showroom') return;
    const halfW = window.innerWidth / 2;
    const halfH = window.innerHeight / 2;

    for (const hs of JETBOT_HOTSPOTS) {
      const pin = this.hotspotPinEls.get(hs.id);
      if (!pin) continue;

      if (hs.partKey === 'rplidarAssy' && !this.lidarTierVisible) {
        pin.style.display = 'none';
        continue;
      }

      _projVec.set(hs.position[0], hs.position[1], hs.position[2]);
      _projVec.project(this.camera);

      if (_projVec.z > 1) {
        pin.style.display = 'none';
        continue;
      }

      const sx = _projVec.x * halfW + halfW;
      const sy = -_projVec.y * halfH + halfH;
      pin.style.display = 'inline-flex';
      pin.style.left = `${sx}px`;
      pin.style.top = `${sy}px`;
    }
  }

  private updateSimStatusBar(): void {
    const el = document.getElementById('sim-status-bar');
    if (!el) return;
    el.textContent = `Tọa độ: X=${(this.pose.x * 0.1).toFixed(2)}m, Z=${(this.pose.z * 0.1).toFixed(2)}m | Vận tốc: ${this.pose.linearVelocity.toFixed(2)} m/s | Vật cản: ${this.obstacles.length} khối`;
  }

  private updateTelemetryDom(telemetry: ReturnType<typeof computeTelemetry>): void {
    const batPct = document.getElementById('tele-bat-pct');
    if (!batPct) return;
    batPct.textContent = `${telemetry.batteryPercent}%`;
    document.getElementById('tele-bat-volt')!.textContent =
      telemetry.batteryVoltage.toFixed(2);
    document.getElementById('tele-bat-bar')!.style.width =
      `${telemetry.batteryPercent}%`;
    document.getElementById('tele-cells-text')!.textContent =
      `Cell 1: ${telemetry.cellVoltages[0].toFixed(2)}V · Cell 2: ${telemetry.cellVoltages[1].toFixed(2)}V · Cell 3: ${telemetry.cellVoltages[2].toFixed(2)}V | Dòng: ${telemetry.currentDrawAmps.toFixed(2)}A (${telemetry.powerWatts.toFixed(1)}W)`;

    document.getElementById('tele-left-rpm')!.innerHTML =
      `${telemetry.leftRpm} <small>RPM</small>`;
    document.getElementById('tele-right-rpm')!.innerHTML =
      `${telemetry.rightRpm} <small>RPM</small>`;
    document.getElementById('tele-vel-text')!.textContent =
      `Vận tốc dài: ${this.pose.linearVelocity.toFixed(2)} m/s · Góc lái: ${this.pose.angularVelocity.toFixed(2)} rad/s · PID Closed-Loop`;

    document.getElementById('tele-lidar-hz')!.textContent =
      `${telemetry.lidarHz} Hz`;
    document.getElementById('tele-lidar-angle')!.textContent =
      `${telemetry.lidarAngleDeg}°`;
    document.getElementById('tele-cpu-temp')!.textContent =
      `${telemetry.cpuTempC.toFixed(1)}°C`;
    document.getElementById('tele-gpu-text')!.textContent =
      `Tải GPU Maxwell (128-core): ${telemetry.gpuLoadPercent}% · Quạt PWM: ${this.powerOn ? 2450 : 0} RPM`;

    const oledDom = document.getElementById('virtual-oled-dom')!;
    if (!this.powerOn) {
      oledDom.innerHTML = `<div class="oled-line">SYSTEM POWER OFF</div><div class="oled-line">SWITCH ON TO BOOT</div><div class="oled-line">12.6V DC STANDBY</div>`;
    } else {
      oledDom.innerHTML = `
        <div class="oled-line">IP: ${telemetry.ipAddress}</div>
        <div class="oled-line green">BAT: ${telemetry.batteryVoltage.toFixed(2)}V (${telemetry.batteryPercent}%)</div>
        <div class="oled-line cyan">ROS: ${telemetry.rosStatus} | ${telemetry.powerWatts.toFixed(1)}W</div>
      `;
    }
  }

  private startRenderLoop(): void {
    const afterDraw = (cb: () => void) => {
      const gl = this.renderer.getContext() as WebGL2RenderingContext;
      if (gl && typeof gl.fenceSync === 'function') {
        const sync = gl.fenceSync(gl.SYNC_GPU_COMMANDS_COMPLETE, 0);
        gl.flush();
        const poll = () => {
          const state = sync && gl.getSyncParameter(sync, gl.SYNC_STATUS);
          if (state === gl.UNSIGNALED) {
            window.setTimeout(poll, 5);
          } else {
            if (sync) gl.deleteSync(sync);
            requestAnimationFrame(cb);
          }
        };
        window.setTimeout(poll, 5);
      } else {
        requestAnimationFrame(cb);
      }
    };

    const tick = () => {
      const rawDt = this.clock.getDelta();
      const dt = Math.min(rawDt, 0.05);
      this.elapsedTotal += dt;
      this.frameCounter++;

      // Continuous rotation of Jetson Nano PWM Fan & RPLIDAR A1 Turret + Belt Pulley when powered
      if (this.powerOn) {
        this.jetbot.animatable.fanImpeller.rotation.y -= dt * 18.0;
        if (this.lidarScanEnabled) {
          const scanDt = Math.min(rawDt, 0.1);
          this.jetbot.animatable.rplidarTurret.rotation.y -= scanDt * 4.5;
          this.jetbot.animatable.rplidarPulley.rotation.y -= scanDt * 4.5 * 4;
        }
      }

      // Update Exploded View layer offsets smoothly
      this.updateExplodedGroups(dt);

      // Step driving, AprilTag Maze, or Code Drawer physics
      this.stepActiveSimulation(dt);

      if (this.mode === 'simulator') {
        if (this.lidarScanEnabled && this.powerOn) {
          this.performLidarScanAndDrawRadar();
        }
        if (this.frameCounter % 2 === 0) {
          this.renderFpvCameraPiP();
          this.updateSimStatusBar();
          this.syncCodeStatusDom();
        }
      } else if (this.mode === 'apriltag') {
        if (this.frameCounter % 2 === 0) {
          this.renderAprilTagFpvAndOverlay();
          this.updateAprilTagHudDom();
          this.syncCodeStatusDom();
        }
      }

      // Update 3D OLED CanvasTexture & Mode 4 Telemetry Dashboard at ~10Hz
      if (this.frameCounter % 6 === 0) {
        const telemetry = computeTelemetry(
          this.pose,
          this.lidarScanEnabled,
          this.powerOn,
          this.elapsedTotal
        );
        this.jetbot.updateOledScreen(telemetry);
        if (this.mode === 'telemetry') {
          this.updateTelemetryDom(telemetry);
        }
      }

      this.controls.update();
      this.renderer.render(this.scene, this.camera);
      this.updateHotspotScreenProjections();

      if (isSoftwareGl) {
        afterDraw(tick);
      } else {
        requestAnimationFrame(tick);
      }
    };

    requestAnimationFrame(tick);
  }
}

document.addEventListener('DOMContentLoaded', () => {
  new JetBotWebApp();
});
